from pathlib import Path
import argparse,json,hashlib,time,math
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from robot_model import Robot,ROOT
ap=argparse.ArgumentParser();ap.add_argument('--phase',choices=['objects','all'],default='all');args=ap.parse_args()
out=ROOT/'outputs';kin=json.loads((ROOT/'inputs/robot_kinematics.json').read_text());hand=np.array(json.loads((ROOT/'inputs/handeye.json').read_text())['T_parent_camera'])
parents=[np.array(j['T_parent_joint']) for j in kin['joints']];children=[np.linalg.inv(j['T_child_joint']) for j in kin['joints']]
axes=[np.eye(3)['XYZ'.index(j['axis'])] for j in kin['joints']]
def fk(q):
 T=np.eye(4)
 for a,axis,P,C in zip(q,axes,parents,children):
  H=np.eye(4);H[:3,:3]=Rotation.from_rotvec(axis*a).as_matrix();T=T@P@H@C
 return T@hand
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def signature(plan_path,model_path,extended=None):
 files=[plan_path,model_path,ROOT/'inputs/handeye.json',ROOT/'inputs/robot_kinematics.json',ROOT/'scripts/robot_model.py',Path(__file__)]
 if extended:files.append(extended)
 return hashlib.sha256(json.dumps({str(f):digest(f) for f in files},sort_keys=True).encode()).hexdigest()
def audit(phase,plan_path,model_path,extended=None):
 data=json.loads(plan_path.read_text());robot=Robot(model_path=model_path);extra=Robot(model_path=extended) if extended else None
 cap=data['captures'];failures=[];ik_rows=[];maxfk=0.;maxpos=0.;maxang=0.;collision_fails=[];extended_fails=[];t0=time.time()
 for i,v in enumerate(cap):
  target=np.array(v['T_base_camera']);q=np.array(v['q_rad'])
  maxfk=max(maxfk,float(np.max(abs(fk(q)-target))))
  initial=np.clip(q+.065*np.sin(np.arange(6)+i*.31+.4),robot.limits[:,0]+.002,robot.limits[:,1]-.002)
  def fun(x):
   T=fk(x);return np.r_[T[:3,3]-target[:3,3],.22*Rotation.from_matrix(target[:3,:3]@T[:3,:3].T).as_rotvec()]
  sol=least_squares(fun,initial,bounds=(robot.limits[:,0]+.001,robot.limits[:,1]-.001),max_nfev=65,ftol=1e-10,xtol=1e-10,gtol=1e-10)
  T=fk(sol.x);pe=float(np.linalg.norm(T[:3,3]-target[:3,3]));ae=float(np.linalg.norm(Rotation.from_matrix(target[:3,:3]@T[:3,:3].T).as_rotvec()))
  good=pe<.001 and ae<.005;maxpos=max(maxpos,pe);maxang=max(maxang,ae)
  if not good:failures.append(dict(sequence=i,position_error_m=pe,rotation_error_rad=ae))
  ik_rows.append(dict(sequence=i,ik_pass=bool(good),position_error_m=pe,rotation_error_rad=ae,solver_nfev=sol.nfev,solution_q_rad=sol.x.tolist()))
  ok,info=robot.check(q)
  if not ok:collision_fails.append(dict(kind='capture',sequence=i,**info))
  if i%100==0:print(phase,'IK_CHECK',i,'/',len(cap),flush=True)
 dense=data['path_dense'];maxdensefk=0.;maxstep=0.;last=None
 for i,v in enumerate(dense):
  q=np.array(v['q_rad']);ok,info=robot.check(q)
  if not ok:collision_fails.append(dict(kind='path_sample',index=i,**info))
  if extra:
   ok,info=extra.check(q)
   if not ok:extended_fails.append(dict(index=i,**info))
  T=fk(q);maxdensefk=max(maxdensefk,float(np.linalg.norm(T[:3,3]-v['camera_position_m'])))
  if last is not None:maxstep=max(maxstep,float(np.max(abs(q-last))))
  last=q
  assert np.isfinite(T).all()
 assert maxfk<2e-6 and maxdensefk<2e-6,(maxfk,maxdensefk)
 assert maxstep<=.02500001,maxstep
 result=dict(cache_signature=signature(plan_path,model_path,extended),phase=phase,plan_path=str(plan_path),plan_sha256=digest(plan_path),model_path=str(model_path),model_sha256=digest(model_path),capture_poses=len(cap),independent_ik_passed=len(cap)-len(failures),independent_ik_failed=len(failures),max_inverse_position_error_m=maxpos,max_inverse_orientation_error_deg=math.degrees(maxang),independent_forward_transform_max_error=maxfk,max_dense_camera_position_error_m=maxdensefk,dense_path_samples=len(dense),max_per_joint_sample_step_rad=maxstep,nominal_collision_or_limit_failures=len(collision_fails),nominal_failures=collision_fails[:50],extended_environment_checked=bool(extra),extended_environment_failure_samples=len(extended_fails),extended_environment_failures=extended_fails[:50],solver='independent scipy least_squares over direct USD joint-transform chain; perturbed initial q for each saved camera pose',trajectory_ik_evidence='all capture poses independently re-solved; every dense pose has checked joint/FK witness',limitations=['native USD joint limits; controller zero/sign mapping unvalidated','live start-to-first-view connection not provided','coarse scene, sampled checks; not physical or continuous collision certification'],ik_failures=failures,ik_pose_results=ik_rows,elapsed_s=time.time()-t0,hardware_execution=False)
 (out/(phase+'_ik_validation.json')).write_text(json.dumps(result,ensure_ascii=False,indent=2))
 print('AUDIT_DONE',phase,{k:v for k,v in result.items() if k not in ['ik_pose_results','nominal_failures','extended_environment_failures']},flush=True)
 return result
object_path=ROOT.parent/'test2/outputs/camera_scan_plan.json';objout=out/'objects_ik_validation.json'
if objout.exists() and json.loads(objout.read_text()).get('cache_signature')==signature(object_path,ROOT.parent/'test2/inputs/robot_scene.xml',ROOT/'inputs/robot_scene_objects_extended.xml'):
 obj=json.loads(objout.read_text());print('REUSE_UNCHANGED_OBJECT_AUDIT',flush=True)
else:obj=audit('objects',object_path,ROOT.parent/'test2/inputs/robot_scene.xml',ROOT/'inputs/robot_scene_objects_extended.xml')
if args.phase=='all':
 bg=audit('background',out/'camera_scan_plan.json',ROOT/'inputs/robot_scene.xml')
 combined=dict(objects={k:v for k,v in obj.items() if k!='ik_pose_results'},background={k:v for k,v in bg.items() if k!='ik_pose_results'},hardware_execution=False,inter_stage_connection='not planned; objects removal changes physical scene and requires a new state read before execution')
 (out/'combined_ik_validation.json').write_text(json.dumps(combined,ensure_ascii=False,indent=2))
