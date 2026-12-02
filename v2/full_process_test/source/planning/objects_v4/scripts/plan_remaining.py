from pathlib import Path
import json,time,math,collections,copy,hashlib,ast
import numpy as np,mujoco
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from safe_robot_model import Robot,ROOT,POLICY,quality,jacobians
OUT=ROOT/'outputs';RUN=ROOT.parents[1];old=json.loads((ROOT.parent/'objects_v2/outputs/execution_plan.json').read_text())
raw=json.loads((ROOT.parent/'objects/outputs/candidates.json').read_text())
scene=json.loads((RUN/'scene/scene_boxes.json').read_text());targets={o['id']:o for o in scene['regions'] if o['role']=='object_candidate'}
patch=raw['patches'];r=Robot();qstart=np.array(json.loads((ROOT/'inputs/live_start.json').read_text())['state']['q_rad']);home=np.array(old['parking_q_rad']);assert r.check(qstart)[0],r.check(qstart);assert r.check(home)[0],('home',r.check(home))
K=json.loads((ROOT/'inputs/handeye.json').read_text())['camera_profile']['render_K'];geomid={o:mujoco.mj_name2id(r.m,mujoco.mjtObj.mjOBJ_GEOM,'env_'+o) for o in targets}
def visible(name,T):
 pts=np.array(patch[name]['points']);norm=np.array(patch[name]['normals']);pos=T[:3,3];cam=(pts-pos)@T[:3,:3];distance=np.linalg.norm(pts-pos,axis=1)
 uv=cam[:,:2]/np.maximum(cam[:,2:3],1e-9)*K[:2]+K[2:]
 valid=(cam[:,2]>.05)&(uv[:,0]>40)&(uv[:,0]<1240)&(uv[:,1]>40)&(uv[:,1]<680)&(np.sum((pos-pts)*norm,axis=1)/distance>.2)
 seen=[];hit=np.array([-1],np.int32)
 for i in np.where(valid)[0]:
  d=mujoco.mj_ray(r.m,r.d,pos,(pts[i]-pos)/distance[i],None,1,r.camera,hit)
  if hit[0]==geomid[name] and abs(d-distance[i])<.006:seen.append(int(i))
 return seen
# Verify the analytical calibrated Jacobian against finite differences at the measured state.
J=jacobians(qstart)[0];num=np.zeros((6,6));eps=1e-5
for j in range(6):
 a=qstart.copy();b=qstart.copy();a[j]+=eps;b[j]-=eps;r.set(a);A=r.wrist_pose().copy();r.set(b);B=r.wrist_pose().copy()
 num[:3,j]=(A[:3,3]-B[:3,3])/(2*eps*.4);num[3:,j]=Rotation.from_matrix(A[:3,:3]@B[:3,:3].T).as_rotvec()/(2*eps)
assert abs(J-num).max()<1e-5,float(abs(J-num).max())
print('JACOBIAN_VALIDATED',float(abs(J-num).max()),flush=True)
rng=np.random.default_rng(20261201);warm=qstart.copy();t0=time.time()
def wrap(q,ref):
 q=np.array(q).copy()
 for j in range(6):
  opts=q[j]+2*np.pi*np.arange(-2,3);opts=opts[(opts>r.limits[j,0]+.002)&(opts<r.limits[j,1]-.002)]
  if not len(opts):return None
  q[j]=opts[np.argmin(abs(opts-ref[j]))]
 return q
def solve(v):
 global warm
 base=np.array(v['T_base_camera']);orig=np.array(v['q_rad']);reason=collections.Counter()
 for roll in [0,180,90,270]:
  desired=base.copy();desired[:3,:3]=base[:3,:3]@Rotation.from_euler('z',roll,degrees=True).as_matrix()
  for seed in [orig,warm,qstart,home,np.array([1.6,-1.8,1.9,-1.7,-1.5,0.])]:
   seed=np.clip(seed,r.limits[:,0]+.003,r.limits[:,1]-.003)
   q,diag=r.ik(desired,seed,maxiter=70)
   if q is None:reason['ik']+=1;continue
   q=wrap(q,qstart)
   if q is None:reason['joint_window']+=1;continue
   ok,info=r.check(q)
   if not ok:reason[info['reason']]+=1;continue
   T=r.camera_pose().copy();vis=visible(v['target'],T)
   if len(vis)<7:reason['occlusion']+=1;continue
   warm=q
   return dict(v,q_rad=q.tolist(),T_base_camera=T.tolist(),roll_adjustment_deg=roll,roll_deg=(v.get('roll_deg',0)+roll)%360,visible_patches=vis,visible_faces=sorted(set(patch[v['target']]['faces'][i] for i in vis)),screen=info,ik=diag)
 return None,dict(reason)
accepted=[];rejected=[];usedids={v['id'] for v in old['captures'][:251]}|{v['id'] for v in json.loads((ROOT.parent/'objects/outputs/execution_plan.json').read_text())['captures'][:27]}
for v0 in old['captures'][251:]:
 v=dict(v0,original_sequence=v0['sequence']);result=solve(v)
 if isinstance(result,dict):accepted.append(result);usedids.add(v['id'])
 else:rejected.append({'original':v,'reasons':result[1]})
 if (len(accepted)+len(rejected))%30==0:
  stat={'stage':'bounded_candidates','processed':len(accepted)+len(rejected),'accepted':len(accepted),'rejected':len(rejected),'elapsed_s':time.time()-t0};(OUT/'progress.json').write_text(json.dumps(stat));print(stat,flush=True)
def band(v):return 'low' if v['elevation_deg']<=25 else ('high' if v['elevation_deg']>=60 else 'middle')
replacements=[]
for bad in rejected:
 v=bad['original'];pool=[x for x in raw['accepted'] if x['id'] not in usedids and x['target']==v['target']]
 pool.sort(key=lambda x:(band(x)!=band(v),abs((x['azimuth_deg']-v['azimuth_deg']+180)%360-180),abs(x['elevation_deg']-v['elevation_deg']),abs(x['distance_m']-v['distance_m'])))
 for alt in pool[:100]:
  result=solve(dict(alt,original_sequence=v['original_sequence']))
  if isinstance(result,dict):
   result['replaces_original_view_id']=v['id'];accepted.append(result);usedids.add(alt['id']);replacements.append({'original_sequence':v['original_sequence'],'original_id':v['id'],'new_id':alt['id']});break
 else:raise RuntimeError('No bounded replacement for '+str(v['original_sequence']))
assert len(accepted)==174
(OUT/'bounded_candidates.json').write_text(json.dumps({'accepted':accepted,'rejected':rejected,'replacements':replacements},ensure_ascii=False,indent=2))
print('CANDIDATES_READY',len(accepted),'REPLACED',len(replacements),'ELAPSED',time.time()-t0,flush=True)
# Checked joint-space connections; bounded wrist and singularity margins apply throughout.
tree=ast.parse((ROOT.parent/'objects/scripts/build_route.py').read_text())
robot=r
for node in tree.body:
 if isinstance(node,ast.FunctionDef) and node.name in ['trace','rrt']:exec(compile(ast.Module(body=[node],type_ignores=[]),'<bounded_rrt>','exec'),globals())
anchors=[home]+[np.array(v['q_rad']) for v in sorted(accepted,key=lambda v:-v['T_base_camera'][2][3])[:24]]
def connect(a,b,rrt_seconds=3):
 if r.edge(a,b)[0]:return [np.array(a),np.array(b)],'joint_linear'
 for mid in anchors[::3]:
  if r.edge(a,mid)[0] and r.edge(mid,b)[0]:return [np.array(a),mid,np.array(b)],'checked_portal'
 path=rrt(a,b,seconds=rrt_seconds)
 if path is not None and all(r.edge(a,b)[0] for a,b in zip(path[:-1],path[1:])):return path,'bounded_rrt'
 return None,None
remaining=accepted.copy();caps=[];segments=[];current=qstart.copy()
while remaining:
 ranked=sorted(range(len(remaining)),key=lambda i:np.linalg.norm((np.array(remaining[i]['q_rad'])-current)*[1,1,1,.8,.8,.6]))
 chosen=None
 for i in ranked[:24]:
  goal=np.array(remaining[i]['q_rad'])
  if r.edge(current,goal)[0]:chosen=i;path=[current.copy(),goal];method='joint_linear';break
 if chosen is None:
  for i in ranked[:5]:
   path,method=connect(current,np.array(remaining[i]['q_rad']))
   if path is not None:chosen=i;break
 if chosen is None:
  # Replace disconnected endpoints with a same-target view, retaining the view budget.
  for i in ranked[:5]:
   bad=remaining[i];pool=[v for v in raw['accepted'] if v['id'] not in usedids and v['target']==bad['target']]
   pool.sort(key=lambda v:(band(v)!=band(bad),abs((v['azimuth_deg']-bad['azimuth_deg']+180)%360-180),abs(v['elevation_deg']-bad['elevation_deg'])))
   for alt in pool[:100]:
    result=solve(dict(alt,original_sequence=bad['original_sequence']))
    if not isinstance(result,dict):continue
    goal=np.array(result['q_rad'])
    if r.edge(current,goal)[0]:path=[current.copy(),goal];method='connected_replacement'
    else:
     path=None
     for mid in anchors[::3]:
      if r.edge(current,mid)[0] and r.edge(mid,goal)[0]:path=[current.copy(),mid,goal];method='portal_replacement';break
    if path is not None:
     replacements.append({'original_sequence':bad['original_sequence'],'original_id':bad['id'],'new_id':result['id'],'reason':'no checked connection to earlier endpoint'})
     result['replaces_original_view_id']=bad['id'];remaining[i]=result;usedids.add(result['id']);chosen=i;print('CONNECTED_REPLACEMENT',bad['target'],bad['id'],result['id'],flush=True);break
   if chosen is not None:break
 if chosen is None:raise RuntimeError('No connected same-target replacement under 40 mm constraints')
 v=remaining.pop(chosen);v['sequence']=len(caps);v['dataset_index']=278+len(caps);caps.append(v);segments.append({'method':method,'control_q_rad':[x.tolist() for x in path],'capture_index':v['sequence']});current=np.array(v['q_rad'])
 if len(caps)%40==0:
  stat={'stage':'bounded_route','connected':len(caps),'remaining':len(remaining),'elapsed_s':time.time()-t0};(OUT/'progress.json').write_text(json.dumps(stat));print(stat,flush=True)
path,method=connect(current,home,rrt_seconds=8)
assert path is not None,'No checked zero-winding parking connection'
segments.append({'method':method,'control_q_rad':[x.tolist() for x in path],'capture_index':None})
# Small joint commands along the checked path; all commands stop (blend=0).
dense=[];waypoints=[];duration=0.;prev=qstart.copy();singular_min=1.;maxstep=0.
for si,seg in enumerate(segments):
 control=seg['control_q_rad'];fine=[np.array(control[0])]
 for a,b in zip(control[:-1],control[1:]):
  a=np.array(a);b=np.array(b);n=max(1,int(np.ceil(max(np.max(abs(b-a))/np.radians(25),abs(b[5]-a[5])/np.radians(20)))))
  fine.extend(a+(b-a)*t for t in np.linspace(0,1,n+1)[1:])
 for wi,(a,b) in enumerate(zip(fine[:-1],fine[1:])):
  n=max(2,int(np.ceil(np.max(abs(b-a))/.005))+1)
  for t in np.linspace(0,1,n):
   q=a+(b-a)*t;ok,info=r.check(q);assert ok,(si,info);singular_min=min(singular_min,info['smallest_scaled_singular_value']);dense.append({'q_rad':q.tolist(),'camera_position_m':r.camera_pose()[:3,3].tolist(),'segment':si})
  capindex=seg['capture_index'] if wi==len(fine)-2 else None;waypoints.append({'q_rad':b.tolist(),'capture_index':capindex,'segment':si});maxstep=max(maxstep,float(np.degrees(np.max(abs(b-a)))))
  d=float(np.max(abs(b-a)));speed=POLICY['first_move_speed_rad_s'] if len(waypoints)==1 else POLICY['speed_rad_s'];acc=POLICY['acceleration_rad_s2'];duration+=2*np.sqrt(d/acc) if d<speed*speed/acc else d/speed+speed/acc
plan={'schema_version':'objects_remaining_40mm_v4','captures':caps,'execution_waypoints':waypoints,'segments':segments,'path_dense':dense,'measured_resume_start_q_rad':qstart.tolist(),'dataset_start_index':278,'total_dataset_target':452,'motion_policy':POLICY,'motion_policy_sha256':hashlib.sha256((ROOT/'inputs/motion_policy.json').read_bytes()).hexdigest(),'source_execution_plan_sha256':hashlib.sha256((ROOT.parent/'objects_v2/outputs/execution_plan.json').read_bytes()).hexdigest(),'timing':{'speed_rad_s':POLICY['speed_rad_s'],'acceleration_rad_s2':POLICY['acceleration_rad_s2'],'first_move_speed_rad_s':POLICY['first_move_speed_rad_s'],'settle_s_per_capture':.2,'blend_radius_m':0.,'estimated_motion_plus_settle_s':duration+.2*len(caps)},'parking_q_rad':home.tolist(),'parking_added_wrist3_turns':0,'replacements':replacements,'approval':{'approved_by_user':'搞定了你就继续接着跑','scope':'reduce motion by 2/3, bound wired camera wrist rotation, improve singularity and joint continuity constraints; continue existing dataset'}}
file=OUT/'execution_plan.json';file.write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
requests={'captures':[],'control_waypoints':[qstart.tolist()]+[w['q_rad'] for w in waypoints]}
H=np.array(json.loads((ROOT/'inputs/handeye.json').read_text())['T_parent_camera'])
for v in caps:
 T=np.array(v['T_base_camera'])@np.linalg.inv(H);requests['captures'].append({'capture_index':v['sequence'],'q_rad':v['q_rad'],'flange_pose':np.r_[T[:3,3],Rotation.from_matrix(T[:3,:3]).as_rotvec()].tolist()})
(OUT/'controller_check_requests.json').write_text(json.dumps(requests))
report={'status':'offline_passed_controller_pending','capture_count':len(caps),'existing_dataset_views':278,'waypoints':len(waypoints),'path_samples':len(dense),'minimum_scaled_singular_value':singular_min,'maximum_joint_command_deg':maxstep,'wrist3_offset_range_deg':np.degrees([min(q['q_rad'][5] for q in dense)-POLICY['wrist3_reference_rad'],max(q['q_rad'][5] for q in dense)-POLICY['wrist3_reference_rad']]).tolist(),'parking_added_turns':0,'estimated_motion_plus_settle_min':(duration+.2*len(caps))/60,'replaced_views':len(replacements),'plan_sha256':hashlib.sha256(file.read_bytes()).hexdigest(),'jacobian_finite_difference_max_error':float(abs(J-num).max()),'policy':POLICY}
(OUT/'final_audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');(OUT/'progress.json').write_text(json.dumps(report));print('BOUNDED_PLAN_READY',json.dumps(report),flush=True)
