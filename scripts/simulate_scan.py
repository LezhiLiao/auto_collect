"""Isaac pilot: solve optical views, sample joint transitions, drive and capture.
Collision checks are conservative link envelopes, NOT certified mesh checking.
"""
from pathlib import Path
import sys,json,argparse,csv,time
import numpy as np
from scipy.spatial.transform import Rotation
P=Path(__file__).resolve().parents[1];sys.path[:0]=[str(P/'env'),str(P/'scripts')]
from place_cube.config import load_config
from place_cube.environment import IsaacPlaceCubeEnvironment
from sim_adapter import install
install(IsaacPlaceCubeEnvironment)
from place_cube.cameras import _calibrated_path_parent
from dataclasses import replace
from PIL import Image
parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);parser.add_argument('--max-views',type=int,default=12);parser.add_argument('--min-elevation',type=float,default=60);parser.add_argument('--azimuth-step',type=float,default=60);parser.add_argument('--all-rolls',action='store_true');parser.add_argument('--phase',choices=['all','objects','background'],default='all');parser.add_argument('--targets',nargs='+');args=parser.parse_args()
if args.max_views<1 or args.azimuth_step<=0:parser.error('positive max-views and azimuth-step required')
args.output=args.output.resolve();args.output.mkdir(parents=True,exist_ok=False)
c=load_config(P/'configs/simulation.yaml');c=replace(c,recording=replace(c.recording,output_dir='/tmp/auto_collect_scan_runtime',save_video=True),runtime=replace(c.runtime,warmup_steps=12),control=replace(c.control,waypoint_ik_iters=70))
env=IsaacPlaceCubeEnvironment(c);l=env.legacy;ctx=env.ctx;report={'real_execution_ready':False,'collision_method':'sampled conservative arm centerline envelopes and tool sphere; not mesh-certified','accepted':[],'rejected':[]};sample_log=[]
handeye=np.array(next(x.extrinsic_matrix for x in c.cameras if x.name=='wrist'))
def matrix(p,q):
 t=np.eye(4);t[:3,:3]=Rotation.from_quat(np.array(q)[[1,2,3,0]]).as_matrix();t[:3,3]=p;return t

def state():
 p,q=l.get_wrist_base_pose_for_record(ctx);now=time.monotonic_ns()
 return {'t_host_ns':now,'clock_domain':'host_monotonic','control_frame':'wrist_3_link','q_rad':ctx.robot.get_dof_positions().numpy()[0,ctx.arm_dof_indices].astype(float).tolist(),'tcp_base_m_rad':np.r_[p,Rotation.from_quat(q[[1,2,3,0]]).as_rotvec()].tolist(),'qd_rad_s':ctx.robot.get_dof_velocities().numpy()[0,ctx.arm_dof_indices].astype(float).tolist(),'tcp_speed_m_rad_s':None,'T_base_camera':(matrix(p,q)@handeye).tolist()}

def set_q(q):
 ctx.robot.set_dof_positions(np.array(q).reshape(1,-1),dof_indices=ctx.arm_dof_indices);ctx.robot.set_dof_position_targets(np.array(q).reshape(1,-1),dof_indices=ctx.arm_dof_indices);l.wait_updates(1)

def geometry_check():
 # Table plane is defined in world coordinates. Sample all arm centerlines,
 # excluding the fixed mount. Tool sphere approximates fingers/camera bracket.
 names=['shoulder_link','upper_arm_link','forearm_link','wrist_1_link','wrist_2_link','wrist_3_link'];points=[]
 for name in names:points.append(l.get_world_pose(ctx.stage,str(Path(ctx.base_link_path).parent/name))[0])
 a,b,cc,d=c.physics.table_plane_abcd;n=np.array([a,b,cc]);norm=np.linalg.norm(n)
 for i in range(1,len(points)-1):
  radius=.055 if i<3 else .045
  for point in np.linspace(points[i],points[i+1],8):
   if (point@n+d)/norm<radius:return 'arm_table_envelope'
 wp,wq=l.get_wrist_base_pose_for_record(ctx);rot=Rotation.from_quat(wq[[1,2,3,0]]).as_matrix();tip=wp+rot@np.array([0,0,.14]);world=l.local_to_world_point(ctx.stage,ctx.base_link_path,tip)
 if (world@n+d)/norm<.055:return 'tool_table_envelope'
 for path in [l.CUBE_PATH,'/World/Task/Plate']:
  if not ctx.stage.GetPrimAtPath(path).IsActive():continue
  bounds=l.get_world_aabb(ctx.stage,path)
  if bounds is not None:
   lo,hi=bounds
   for point in [world,*points[2:]]:
    if np.all(point>lo-.06) and np.all(point<hi+.06):return 'object_envelope'
 # Sampled non-neighbor centerline separation, excluding adjacent rigid links.
 seg=[np.linspace(points[i],points[i+1],8) for i in range(len(points)-1)]
 for i in range(len(seg)):
  for j in range(i+3,len(seg)):
   if np.linalg.norm(seg[i][:,None]-seg[j][None,:],axis=-1).min()<.08:return 'self_envelope'
 return None

try:
 obs,meta=env.reset(1)
 depths={};camera_meta={}
 for cam in c.cameras:
  path,_=_calibrated_path_parent(cam,ctx);rp=l.rep.create.render_product(path,(c.recording.width,c.recording.height));ann=l.rep.AnnotatorRegistry.get_annotator('distance_to_image_plane',device='cpu');ann.attach([rp]);depths[cam.name]=ann
  uc=l.UsdGeom.Camera(ctx.stage.GetPrimAtPath(path));f=uc.GetFocalLengthAttr().Get();ha=uc.GetHorizontalApertureAttr().Get();va=uc.GetVerticalApertureAttr().Get();w,h=c.recording.width,c.recording.height
  camera_meta[cam.name]={'synthetic':True,'streams':{'color':{'intrinsics':{'width':w,'height':h,'fx':w*f/ha,'fy':h*f/va,'ppx':w/2+uc.GetHorizontalApertureOffsetAttr().Get()*w/ha,'ppy':h/2-uc.GetVerticalApertureOffsetAttr().Get()*h/va,'model':'none','coeffs':[0]*5}},'depth':{'units_m':.0001,'aligned_to_color':True}},'extrinsics':{'depth_to_color':{'rotation':np.eye(3).reshape(-1).tolist(),'translation_m':[0,0,0]}},'calibration_source':'Isaac configured camera; verify projection offsets before reconstruction'}
  camera_meta[cam.name]['parent_frame']=cam.frame
  camera_meta[cam.name]['T_parent_camera']=cam.extrinsic_matrix
  camera_meta[cam.name]['streams']['depth']['intrinsics']=camera_meta[cam.name]['streams']['color']['intrinsics'].copy()
 plan=json.loads((P/'outputs/candidate_plan.json').read_text());initial=state()['q_rad']
 for phase in (['objects','background'] if args.phase=='all' else [args.phase]):
  if phase=='background':
   set_q(initial)
   for path in [l.CUBE_PATH,'/World/Task/Plate']:ctx.stage.GetPrimAtPath(path).SetActive(False)
   l.wait_updates(4)
  root=args.output/phase;scan=root/'scan';scan.mkdir(parents=True)
  for name,outname in [('wrist','wrist'),('overview','fixed')]:
   for stream in ['color','depth']:(scan/outname/stream).mkdir(parents=True)
   (scan/outname/'meta.json').write_text(json.dumps(camera_meta[name],indent=2))
  count=0;states=[];indices={'wrist':[],'fixed':[]};selected=[];phase_start=np.array(state()['q_rad'])
  candidates=[v for v in plan['views'] if v['phase']==phase and (not args.targets or v['target'] in args.targets) and (args.all_rolls or v['roll_deg']==0) and v['elevation_deg']>=args.min_elevation and v['azimuth_deg']%args.azimuth_step==0]
  candidates.sort(key=lambda v:(v['elevation_deg'],v['azimuth_deg'],v['target']))
  for v in candidates:
   if len(selected)>=args.max_views:break
   set_q(phase_start)
   previous=np.array(state()['q_rad']);target=np.array(v['T_base_control']);quat=Rotation.from_matrix(target[:3,:3]).as_quat()[[3,0,1,2]]
   env._solve_arm_ik(target[:3,3],quat)
   st=state();actual=np.array(st['tcp_base_m_rad']);pe=np.linalg.norm(actual[:3]-target[:3,3]);re=np.linalg.norm((Rotation.from_rotvec(actual[3:]).inv()*Rotation.from_matrix(target[:3,:3])).as_rotvec());goal=np.array(st['q_rad'])
   reason='ik_error' if pe>.004 or re>.04 else None
   if np.any(np.abs(goal)>2*np.pi):reason='joint_limit'
   if reason is None:
    for q in np.linspace(previous,goal,max(2,int(np.max(abs(goal-previous))/.04)+1)):
     set_q(q);reason=geometry_check()
     if reason:break
   set_q(previous)
   if reason:
    report['rejected'].append({'view':v['id'],'reason':reason,'position_error_m':float(pe)});(args.output/'planning_report.json').write_text(json.dumps(report,indent=2));print('REJECT',v['id'],reason,flush=True);continue
   selected.append({'view':v,'goal_q_rad':goal.tolist(),'start_q_rad':previous.tolist()});set_q(phase_start)
  (root/'planned_trajectory.json').write_text(json.dumps({'synthetic_preflight':True,'real_execution_ready':False,'waypoints':selected},indent=2))
  set_q(phase_start)
  for item in selected:
   v=item['view'];goal=np.array(item['goal_q_rad']);previous=np.array(state()['q_rad'])
   # Execute the preflighted plan, without feedback-driven view generation.
   for q in np.linspace(previous,goal,max(2,int(np.max(abs(goal-previous))/.025)+1)):
    ctx.robot.set_dof_position_targets(q.reshape(1,-1),dof_indices=ctx.arm_dof_indices);l.wait_updates(3);sample_log.append(state())
   for _ in range(120):
    l.wait_updates(1);s=state()
    if max(abs(np.array(s['qd_rad_s'])))<.002 and max(abs(np.array(s['q_rad'])-goal))<.006:break
   else:
    (args.output/'execution_failure.json').write_text(json.dumps({'phase':phase,'view':v,'goal_q_rad':goal.tolist(),'actual_state':state(),'reason':'drive_not_settled'},indent=2))
    raise RuntimeError('Drive failed to settle; abort plan instead of using an unvalidated transition')
   before=state();l.wait_updates(5)
   for name,outname in [('wrist','wrist'),('overview','fixed')]:
    rgb=l.capture_frame(env._camera_annotators[name]);depth=np.asarray(depths[name].get_data());valid=np.isfinite(depth)&(depth>0)&(depth<6.5535);raw=np.where(valid,np.round(np.where(valid,depth,0)*10000),0).astype('uint16')
    Image.fromarray(rgb).save(scan/outname/'color'/f'{count:06d}.png');Image.fromarray(raw).save(scan/outname/'depth'/f'{count:06d}.png');indices[outname].append({'frame':count,'index':count,'host_ts_ns':state()['t_host_ns']})
   after=state();states.append({'stop':count,'synthetic':True,'clock_domain':'host_monotonic','state_before':before,'state_after':after,'planned_view_id':v['id'],'stationary_since_host_ns':before['t_host_ns'],'T_base_camera':after['T_base_camera']});report['accepted'].append({'phase':phase,'frame':count,'view':v['id'],'target':v['target'],'azimuth_deg':v['azimuth_deg'],'elevation_deg':v['elevation_deg']});count+=1
   (scan/'states.jsonl').write_text(''.join(json.dumps(s)+'\n' for s in states))
   (args.output/'planning_report.json').write_text(json.dumps(report,indent=2));print('CAPTURE',phase,count,flush=True)
   # The user permits long routes: return through this view's checked home edge.
   previous=np.array(state()['q_rad']);home=np.array(item['start_q_rad'])
   for q in np.linspace(previous,home,max(2,int(np.max(abs(home-previous))/.025)+1)):
    ctx.robot.set_dof_position_targets(q.reshape(1,-1),dof_indices=ctx.arm_dof_indices);l.wait_updates(3);sample_log.append(state())
   l.wait_updates(20)
  (scan/'states.jsonl').write_text(''.join(json.dumps(s)+'\n' for s in states))
  for name,rows in indices.items():
   with (scan/name/'index.csv').open('w') as f:
    writer=csv.DictWriter(f,fieldnames=['frame','index','host_ts_ns']);writer.writeheader();writer.writerows(rows)
  (scan/'summary.json').write_text(json.dumps({'synthetic':True,'frames':count,'T_control_camera':handeye.tolist(),'legacy_import_ready':False,'limitations':['no hardware exposure-window fields','approximate collision checks','no target visibility gate yet']},indent=2))
  (root/'trajectory.json').write_text(json.dumps({'format':'sim_actual_trajectory_v1','samples':sample_log}));sample_log=[]
 (args.output/'planning_report.json').write_text(json.dumps(report,indent=2))
except Exception:
 (args.output/'run_status.json').write_text(json.dumps({'status':'failed','real_execution_ready':False}))
 import traceback;traceback.print_exc();sys.stdout.flush();sys.stderr.flush()
 raise
else:
 (args.output/'run_status.json').write_text(json.dumps({'status':'completed_simulation_pilot','real_execution_ready':False}))
finally:env.close()
