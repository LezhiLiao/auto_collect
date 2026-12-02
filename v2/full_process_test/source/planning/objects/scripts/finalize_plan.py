from pathlib import Path
import json,time,hashlib,ast
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from robot_model import Robot,ROOT
out=ROOT/'outputs';robot=Robot();rng=np.random.default_rng(20261201)
checkpoint=out/'route_repair_checkpoint.json'
p=json.loads((checkpoint if checkpoint.exists() else out/'camera_scan_plan.json').read_text());q0=np.array(json.loads((ROOT/'inputs/live_start.json').read_text())['q_rad'])
# Reuse only connector definitions, never rerun candidate selection or route construction.
tree=ast.parse((ROOT/'scripts/build_route.py').read_text().replace('step=.025','step=.01').replace('range(1400)','range(6000)').replace('minimum(a,b)-.9','minimum(a,b)-1.6').replace('maximum(a,b)+.9','maximum(a,b)+1.6'))
for node in tree.body:
 if isinstance(node,ast.FunctionDef) and node.name in ['near','trace','rrt']:exec(compile(ast.Module(body=[node],type_ignores=[]),'<checked_connector>','exec'),globals())
raw=json.loads((out/'candidates.json').read_text());anchors=sorted(raw['accepted'],key=lambda v:-v['T_base_camera'][2][3])[:40]
def connect(a,b):
 if robot.edge(a,b,step=.01)[0]:return [a,b],'joint_linear'
 for sigma in [.02,.05,.12,.25,.6,1.]:
  for _ in range(30):
   mid=np.clip((a+b)/2+rng.normal(0,sigma,6),robot.limits[:,0]+.003,robot.limits[:,1]-.003)
   if robot.edge(a,mid,step=.01)[0] and robot.edge(mid,b,step=.01)[0]:return [a,mid,b],'local_clearance_detour'
 for v in anchors:
  mid=near(v['q_rad'],a)
  if robot.edge(a,mid,step=.01)[0] and robot.edge(mid,b,step=.01)[0]:return [a,mid,b],'high_portal'
 path=rrt(a,b,seconds=35)
 assert path is not None,'No checked live start/return connector'
 return path,'rrt_connect'
a,am=connect(q0,np.array(p['captures'][0]['q_rad']))
last=np.array(p['captures'][-1]['q_rad']);parking=near(q0,last)
b,bm=connect(last,parking)
p['entry']={'method':am,'control_q_rad':[x.tolist() for x in a],'start_is_measured':True}
p['exit']={'method':bm,'control_q_rad':[x.tolist() for x in b],'parking_q_rad':parking.tolist(),'parking_pose_matches_initial':True,'joint_winding_offset_rad':(parking-q0).tolist()}
segments=[p['entry']]+p['legs']+[p['exit']]
repairs=p.get('final_clearance_repairs',[])
for si,leg in enumerate(segments):
 failure=None
 for aa,bb in zip(leg['control_q_rad'][:-1],leg['control_q_rad'][1:]):
  ok,info=robot.edge(np.array(aa),np.array(bb),step=.01)
  if not ok:failure=info;break
 if failure is not None:
  print('REPAIR_REQUIRED',si,failure,flush=True)
  replacement,method=connect(np.array(leg['control_q_rad'][0]),np.array(leg['control_q_rad'][-1]))
  leg['control_q_rad']=[x.tolist() for x in replacement]
  leg['method']=method
  repairs.append({'segment':si,'original_failure':failure,'repair':method})
  p['final_clearance_repairs']=repairs
  checkpoint.write_text(json.dumps(p))
  print('REPAIRED',si,method,flush=True)
p['final_clearance_repairs']=repairs
dense=[];execution=[];motion_s=0.;checks=0;min_env=None
def duration(a,b):
 delta=float(np.max(abs(np.array(b)-a)))
 return 2*np.sqrt(delta/.2) if delta<.05 else delta/.1+.5
for si,leg in enumerate(segments):
 for j,(aa,bb) in enumerate(zip(leg['control_q_rad'][:-1],leg['control_q_rad'][1:])):
  aa=np.array(aa);bb=np.array(bb);n=max(2,int(np.ceil(np.max(abs(bb-aa))/.01))+1)
  for t in np.linspace(0,1,n):
   q=aa+(bb-aa)*t;ok,info=robot.check(q);assert ok,(si,j,info);checks+=1
   dense.append({'q_rad':q.tolist(),'camera_position_m':robot.camera_pose()[:3,3].tolist(),'segment':si})
  capture_index=si if si<len(p['captures']) and j==len(leg['control_q_rad'])-2 else None
  execution.append({'q_rad':bb.tolist(),'capture_index':capture_index,'segment':si});motion_s+=duration(aa,bb)
# Separate IK implementation directly from the measured calibrated DH.
factory=json.loads((ROOT/'inputs/controller_kinematics.json').read_text())['kinematics_info'];hand=np.array(json.loads((ROOT/'inputs/handeye.json').read_text())['T_parent_camera'])
def fk(q):
 T=np.eye(4)
 for i in range(6):
  th=q[i]+factory['DHtheta'][i];al=factory['DHalpha'][i];a=factory['DHa'][i];d=factory['DHd'][i];c,s=np.cos(th),np.sin(th);ca,sa=np.cos(al),np.sin(al)
  T=T@np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1]])
 return T@hand
inverse=[];controller_requests=[]
for cap in p['captures']:
 target=np.array(cap['T_base_camera']);q=np.array(cap['q_rad'])
 def residual(x):
  T=fk(x);return np.r_[T[:3,3]-target[:3,3],Rotation.from_matrix(target[:3,:3]@T[:3,:3].T).as_rotvec()*.2]
 seed=np.clip(q+.025,robot.limits[:,0]+1e-4,robot.limits[:,1]-1e-4)
 sol=least_squares(residual,seed,bounds=(robot.limits[:,0]+1e-5,robot.limits[:,1]-1e-5),max_nfev=80,ftol=1e-11,xtol=1e-11,gtol=1e-11)
 T=fk(sol.x);e=float(np.linalg.norm(T[:3,3]-target[:3,3]));ang=float(np.degrees(Rotation.from_matrix(T[:3,:3].T@target[:3,:3]).magnitude()))
 assert e<.001 and ang<.2,(cap['sequence'],e,ang)
 inverse.append({'capture_index':cap['sequence'],'position_error_m':e,'rotation_error_deg':ang})
 flange=target@np.linalg.inv(hand);controller_requests.append({'capture_index':cap['sequence'],'q_rad':q.tolist(),'flange_pose':np.r_[flange[:3,3],Rotation.from_matrix(flange[:3,:3]).as_rotvec()].tolist()})
p.update(schema_version='full_process_test.objects.plan.v1',path_dense=dense,execution_waypoints=execution,live_start_connection='checked from measured returned registration pose; must still match at execution start',joint_convention='controller q equals model q; USD base rotated 180deg around Z; factory-calibrated DH camera FK',timing={'speed_rad_s':.10,'acceleration_rad_s2':.20,'blend_radius_m':0.,'estimated_motion_s':motion_s,'settle_s_per_capture':.4,'estimated_motion_plus_settle_s':motion_s+.4*len(p['captures']),'not_included':'sensor warmup, actual frame transfer/backpressure, lighting bracket and unforeseen stop time'},collision_scope='full mesh model and current coarse registered scene; 30mm environment and 8mm self clearance; all final segments sampled at <=0.01rad/joint',hardware_execution=False,approval={'phase':'objects','status':'awaiting_user_confirmation'})
p['summary'].update(status='current_run_connected_checked_preview',path_configuration_samples=checks,planned_capture_views=len(p['captures']),live_entry_checked=True,parking_return_checked=True)
p['summary']['camera_path_length_m']=float(np.linalg.norm(np.diff(np.array([x['camera_position_m'] for x in dense]),axis=0),axis=1).sum())
planfile=out/'camera_scan_plan.json';planfile.write_text(json.dumps(p,ensure_ascii=False,indent=2)+'\n')
audit={'status':'offline_final_audit_passed_controller_check_pending','capture_count':len(inverse),'independent_ik_passed':len(inverse),'dense_path_samples_checked':checks,'collision_failures':0,'live_entry_checked':True,'parking_return_checked':True,'plan_sha256':hashlib.sha256(planfile.read_bytes()).hexdigest(),'dependencies':{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in [ROOT/'inputs/robot_scene.xml',ROOT/'inputs/handeye.json',ROOT/'inputs/controller_kinematics.json',ROOT/'scripts/robot_model.py']},'maximum_independent_ik_position_error_m':max(v['position_error_m'] for v in inverse),'maximum_independent_ik_rotation_error_deg':max(v['rotation_error_deg'] for v in inverse),'inverse_details':inverse}
(out/'final_audit.json').write_text(json.dumps(audit,indent=2)+'\n')
(out/'controller_check_requests.json').write_text(json.dumps({'captures':controller_requests,'control_waypoints':[w['q_rad'] for w in execution]},indent=2)+'\n')
coverage=json.loads((out/'coverage_report.json').read_text());coverage['summary']=p['summary'];(out/'coverage_report.json').write_text(json.dumps(coverage,ensure_ascii=False,indent=2)+'\n')
print('FINAL_OBJECT_PLAN',len(p['captures']),'CAPTURES',checks,'SAMPLES',len(execution),'CONTROL_WAYPOINTS','MOTION_MIN',motion_s/60,'PLUS_SETTLE_MIN',(motion_s+.4*len(p['captures']))/60,flush=True)
print('LIVE_ENTRY_EXIT',am,bm,'SHA256',audit['plan_sha256'],flush=True)
print('CLEARANCE_REPAIRS',len(repairs),flush=True)
