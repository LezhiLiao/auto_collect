"""Deadline-bound observation IK + one final audit + bounded local connector repair."""
import importlib.util, json, time, hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .config import digest
from .observations import generate, visible, scoped_regions
from .coverage import audit as audit_coverage, pose_angles

def adapter_for(cfg):
    if cfg['mode']=='demo':return DemoAdapter()
    spec=cfg['robot'].get('adapter')
    if not spec:raise ValueError('Real planning requires a pure numeric robot adapter; see docs/ADAPTER.md')
    path,factory=spec.rsplit(':',1);path=Path(path).resolve()
    if path.parent==Path(__file__).parent and path.stem in ['urdf_adapter','v2_franka_adapter']:
        m=importlib.import_module('autocollect.'+path.stem)
    else:
        s=importlib.util.spec_from_file_location('autocollect_external_adapter',path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
    adapter=getattr(m,factory)(cfg)
    original_identity=adapter.identity;code_hash=hashlib.sha256(Path(path).read_bytes()).hexdigest()
    adapter.identity=lambda:dict(original_identity(),adapter_code_sha256=code_hash)
    if not adapter.geometry_verified:raise ValueError('Robot, gripper, camera and mount geometry must be verified before real planning')
    return adapter

class DemoAdapter:
    """Analytic virtual camera robot for UI/integration tests, never a real robot."""
    geometry_verified=False
    lower=np.array([-2,-2,-1,-7,-7,-7]);upper=-lower
    initial_q=np.array([.5,0.,.6,0.,0.,0.])
    gripper_camera_offset=np.array([0.,0.,-.03])
    def identity(self):return {'kind':'analytic_demo','hardware_capable':False}
    def ik(self,T,seed,position_tolerance,orientation_tolerance):return np.r_[T[:3,3],Rotation.from_matrix(T[:3,:3]).as_rotvec()]
    def fk(self,q):
        T=np.eye(4);T[:3,3]=q[:3];T[:3,:3]=Rotation.from_rotvec(q[3:]).as_matrix();return T
    def sigma(self,q):return 1.
    def gripper_min_z_at_camera(self,T):return float((T[:3,3]+T[:3,:3]@self.gripper_camera_offset)[2])
    def check(self,q,scene,clearance):
        T=self.fk(q);xyz=T[:3,3]
        if xyz[2] < scene['table']['z_m']+.005:return False,'camera_below_table'
        for b in scene.get('keepouts',[]):
            if np.all(xyz>=np.array(b['min_m'])-clearance) and np.all(xyz<=np.array(b['max_m'])+clearance):return False,'keepout'
        return True,'demo_camera_only'

def cheap(adapter,q,p):
    return np.isfinite(q).all() and np.all(q>=adapter.lower) and np.all(q<=adapter.upper) and adapter.sigma(q)>=p['min_scaled_sigma']

def make_plan(cfg,scene,usable,phase,deadline=None,on_progress=None):
    started=time.monotonic();p=cfg['planning'];deadline=deadline or started+p['max_seconds'];adapter=adapter_for(cfg)
    def budget():
        if time.monotonic()>deadline:raise TimeoutError('Planning exceeded budget; incomplete plans cannot execute')
    rows=generate(cfg,scene,usable,adapter,phase); budget()
    views=[];previous=np.array(adapter.initial_q);rejected=[]
    for i,row in enumerate(rows):
        budget();solution=None
        seeds=[previous,np.array(adapter.initial_q)][:p['max_ik_seeds']]
        for candidate in row['camera_candidates']:
            T=np.array(candidate)
            for seed in seeds:
                budget();q=adapter.ik(T,seed,p['position_tolerance_m'],np.deg2rad(p['orientation_tolerance_deg']))
                if q is None:continue
                q=np.array(q);C=adapter.fk(q)
                if not cheap(adapter,q,p) or not visible(C,row['target'],usable):continue
                if np.linalg.norm(C[:3,3]-T[:3,3])>p['position_tolerance_m']:continue
                if Rotation.from_matrix(C[:3,:3]@T[:3,:3].T).magnitude()>np.deg2rad(p['orientation_tolerance_deg']):continue
                if phase=='objects':
                    top=row['target']['center_m'][2]+row['target']['size_m'][2]/2
                    if abs(adapter.gripper_min_z_at_camera(C)-top-row['layer_m'])>p['height_tolerance_m']:continue
                    if p['objects'].get('coverage_policy')=='balanced':
                        tilt,_,_=pose_angles(C,row['target'],p['objects']['azimuth_bins']);lo,hi=p['objects']['view_types'][row['view_type']]['tilt_deg']
                        if not lo<=tilt<=hi:continue
                solution=(q,C);break
            if solution:break
        if solution is None:rejected.append({'index':i,'target':row['target']['id'],'group':row['group'],'reason':'No candidate meets IK/singularity/height/usable-view tolerances'});continue
        q,C=solution;v={k:val for k,val in row.items() if k!='camera_candidates'};v.update(index=len(views),q=q.tolist(),T_base_camera=C.tolist());v['actual_camera_z_m']=float(C[2,3])
        if phase=='objects':v['actual_gripper_gap_m']=adapter.gripper_min_z_at_camera(C)-(row['target']['center_m'][2]+row['target']['size_m'][2]/2)
        if hasattr(adapter,'preview'):v['robot_preview']=adapter.preview(q)
        v['view_id']=f'{phase}:{i:06d}'
        views.append(v);previous=q
        if on_progress and (len(views)==1 or len(views)%20==0):on_progress({'phase':phase,'accepted':len(views),'expected':len(rows),'views':list(views),'scene':scene,'status':'draft_not_executable'})
    expected=p[phase]['count']
    if len(views)!=expected:raise ValueError(json.dumps({'error':'incomplete_observations','expected':expected,'actual':len(views),'rejected':rejected[:20]}))
    coverage=audit_coverage(views,scene,p['objects']) if phase=='objects' else {}
    # Fixed semantic phase order, then bounded greedy ordering within a phase; no global solver.
    remaining=list(views);ordered=[];previous=np.array(adapter.initial_q)
    while remaining:
        budget();i=min(range(len(remaining)),key=lambda i:np.linalg.norm(np.array(remaining[i]['q'])-previous));v=remaining.pop(i);ordered.append(v);previous=np.array(v['q'])
    for i,v in enumerate(ordered):v['index']=i
    commands=[];previous=np.array(adapter.initial_q);repairs=[];cache={}
    def audit_line(a,b):
        key=(tuple(np.round(a,10)),tuple(np.round(b,10)))
        if key in cache:return cache[key]
        n=max(2,int(np.ceil(np.max(abs(b-a))/max(.04,p['dense_step_rad']*8)))+1)
        for t in np.linspace(0,1,n):
            budget();q=a+(b-a)*t
            if not cheap(adapter,q,p):cache[key]=(False,'joint_or_singularity');return cache[key]
            ok,why=adapter.check(q,scene,p['clearance_m'])
            if not ok:cache[key]=(False,why);return cache[key]
        cache[key]=(True,None);return cache[key]
    rng=np.random.default_rng(0)
    for v in ordered+[None]:
        target=np.array(adapter.initial_q if v is None else v['q']);capture=None if v is None else v['index'];path=[previous,target]
        ok,why=audit_line(previous,target)
        if not ok:
            for attempt in range(p['local_repair_attempts']):
                budget();mid=(previous+target)/2+rng.normal(0,.04*(1+attempt//3),len(target));mid=np.clip(mid,adapter.lower,adapter.upper)
                if audit_line(previous,mid)[0] and audit_line(mid,target)[0]:path=[previous,mid,target];repairs.append({'capture_index':capture,'initial_failure':why,'attempts':attempt+1});break
            else:raise ValueError(f'Connection failed: {why}; bounded local repair exhausted')
        for j,(a,b) in enumerate(zip(path,path[1:])):
            if np.max(abs(b-a))<1e-9 and capture is None:continue
            commands.append({'start_q':a.tolist(),'target_q':b.tolist(),'capture_index':capture if j==len(path)-2 else None,'speed_rad_s':cfg['robot']['joint_speed_rad_s']})
        if v is not None:v['command_index']=len(commands)-1
        previous=target
    scene_hash=digest(scene);model=adapter.identity();usable_hash=digest(usable)
    result={'schema_version':3,'coverage':coverage,'phase':phase,'expected_count':expected,'views':ordered,'commands':commands,'initial_q':np.array(adapter.initial_q).tolist(),'park_q':np.array(adapter.initial_q).tolist(),'binding':{'implementation':implementation_hash(),'config':digest(cfg),'scene':scene_hash,'usable_view':usable_hash,'robot':digest(model)},'model':model,'usable_view':usable,'scene':scene,'repairs':repairs,'elapsed_seconds':time.monotonic()-started,'mode':cfg['mode'],'provisional_scene':phase=='background','generator_check':'passed','hardware_ready':False}
    if phase=='background':
        covered={v['region'].get('kind',v['region']['id']) for v in ordered}
        requested=p['background'].get('include',[])
        result['background_scope']={'requested':requested,'covered_categories':sorted(covered),
                                    'not_observed':sorted(set(requested)-covered)}
    result['plan_hash']=digest(result);return result

class PathVerificationError(ValueError):
    def __init__(self,errors):self.errors=errors;super().__init__(f'Independent path verification failed: {errors[:5]}')

def implementation_hash():
    return digest({name:hashlib.sha256((Path(__file__).parent/name).read_bytes()).hexdigest() for name in ['planner.py','observations.py','config.py','coverage.py']})

def verify_plan(plan,cfg,adapter=None,deadline=None,_cache=None):
    """Independent saved-plan pass: do not trust generator marks or cached segment verdicts."""
    started=time.monotonic();deadline=deadline or started+cfg['planning']['max_seconds'];a=adapter or adapter_for(cfg);p=cfg['planning'];raw=dict(plan);expected=raw.pop('plan_hash')
    if digest(raw)!=expected:raise ValueError('Plan hash mismatch')
    if plan['binding'].get('implementation')!=implementation_hash():raise ValueError('Planning/checker implementation changed')
    if plan['binding']['config']!=digest(cfg) or plan['binding']['robot']!=digest(a.identity()) or plan['binding']['scene']!=digest(plan['scene']) or plan['binding']['usable_view']!=digest(plan['usable_view']):raise ValueError('Plan dependency changed')
    if plan['expected_count']!=p[plan['phase']]['count']:raise ValueError('Plan count differs from configured phase budget')
    previous=np.array(plan['initial_q']);seen=[];samples=0;errors=[]
    for ci,c in enumerate(plan['commands']):
        start=np.array(c['start_q']);target=np.array(c['target_q'])
        if np.max(abs(start-previous))>1e-8:raise ValueError('Disconnected trajectory')
        key=digest([plan['binding'],start.tolist(),target.tolist()]);cached=(_cache or {}).get(key)
        if cached is not None:samples+=cached
        else:
            n=max(2,int(np.ceil(np.max(abs(target-start))/p['dense_step_rad']))+1);passed=True
            for t in np.linspace(0,1,n):
                if time.monotonic()>deadline:raise TimeoutError('Final verification exceeded planning budget')
                q=start+(target-start)*t;samples+=1
                if not cheap(a,q,p):errors.append([ci,'joint_or_singularity']);passed=False;break
                ok,why=a.check(q,plan['scene'],p['clearance_m'])
                if not ok:errors.append([ci,why]);passed=False;break
            if passed and _cache is not None:_cache[key]=n
        if c['capture_index'] is not None:
            i=c['capture_index'];v=plan['views'][i];seen.append(i);C=a.fk(target)
            if v['index']!=i or v['command_index']!=ci or np.max(abs(target-v['q']))>1e-8:raise ValueError('Capture binding mismatch')
            if np.max(abs(C-np.array(v['T_base_camera'])))>1e-7 or not visible(C,v['target'],plan['usable_view']):raise ValueError('Saved camera pose or usable view failed')
            if plan['phase']=='objects':
                if v['layer_m'] not in p['objects']['layers_m']:raise ValueError('Unconfigured object layer')
                top=v['target']['center_m'][2]+v['target']['size_m'][2]/2
                if abs(a.gripper_min_z_at_camera(C)-top-v['layer_m'])>p['height_tolerance_m']:raise ValueError('Gripper layer height failed')
        previous=target
    if errors:raise PathVerificationError(errors)
    if seen!=list(range(plan['expected_count'])) or len(plan['views'])!=plan['expected_count'] or np.max(abs(previous-plan['park_q']))>1e-8:raise ValueError('Capture count or parking mismatch')
    if plan['phase']=='objects':audit_coverage(plan['views'],plan['scene'],p['objects'])
    if plan['phase']=='background':
        expected=__import__('autocollect.config',fromlist=['allocate']).allocate(plan['expected_count'],[p['background']['operation_ratio'],p['background']['context_ratio']])
        actual=[sum(v['group']==k for v in plan['views']) for k in ['operation','context']]
        if actual!=expected:raise ValueError('Background quotas changed')
        allowed={r['id']:r for group in ['operation','context'] for r in scoped_regions(plan['scene'][group+'_regions'],p['background'])}
        for view in plan['views']:
            region=allowed.get(view['region']['id'])
            if region is None or digest(region)!=digest(view['region']):raise ValueError('Background region outside requested scope')
    return {'status':'passed','plan_hash':plan['plan_hash'],'samples':samples,'elapsed_seconds':time.monotonic()-started,'independent':True,'mode':cfg['mode'],'nominal_geometry_only':True}


def repair_final_connections(plan,cfg,errors,deadline):
    """Repair only the failed saved connections; independent verifier reuses other verdicts."""
    adapter=adapter_for(cfg);p=cfg['planning'];bad={x[0] for x in errors};commands=[];rng=np.random.default_rng(3)
    def line(a,b):
        for t in np.linspace(0,1,max(2,int(np.ceil(max(abs(b-a))/p['dense_step_rad']))+1)):
            if time.monotonic()>deadline:raise TimeoutError('Local final-path repair budget expired')
            q=a+(b-a)*t
            if not cheap(adapter,q,p) or not adapter.check(q,plan['scene'],p['clearance_m'])[0]:return False
        return True
    for i,c in enumerate(plan['commands']):
        path=[np.array(c['start_q']),np.array(c['target_q'])]
        if i in bad:
            a,b=path
            for attempt in range(p['local_repair_attempts']):
                mid=np.clip((a+b)/2+rng.normal(0,.04*(1+attempt//3),len(a)),adapter.lower,adapter.upper)
                if line(a,mid) and line(mid,b):path=[a,mid,b];break
            else:raise ValueError(f'Final connector {i} needs agent intervention; bounded local repair exhausted')
        for j,(a,b) in enumerate(zip(path,path[1:])):
            d=dict(c,start_q=a.tolist(),target_q=b.tolist(),capture_index=c['capture_index'] if j==len(path)-2 else None);commands.append(d)
            if d['capture_index'] is not None:plan['views'][d['capture_index']]['command_index']=len(commands)-1
    plan['commands']=commands;plan['repairs'].append({'final_verifier_failed_edges':sorted(bad),'unchanged_edges_reused':True});plan.pop('plan_hash');plan['plan_hash']=digest(plan);return plan
