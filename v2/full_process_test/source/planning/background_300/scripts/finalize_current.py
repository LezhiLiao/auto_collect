from pathlib import Path
import json,ast,time,hashlib,collections
import numpy as np
from scipy.spatial.transform import Rotation
from safe_robot_model import Robot,ROOT,POLICY
OUT=ROOT/'outputs';p=json.loads((OUT/'camera_scan_plan.json').read_text());r=Robot();robot=r;rng=np.random.default_rng(20261202)
start=np.array(json.loads((ROOT/'inputs/live_start.json').read_text())['q_rad']);home=start.copy()
tree=ast.parse((ROOT/'scripts/build_route.py').read_text())
for node in tree.body:
 if isinstance(node,ast.FunctionDef) and node.name in ['trace','rrt']:exec(compile(ast.Module(body=[node],type_ignores=[]),'<background_connector>','exec'),globals())
anchors=[home]+[np.array(v['q_rad']) for v in sorted(p['captures'],key=lambda v:-v['T_base_camera'][2][3])[:30]]
def connect(a,b):
 if r.edge(a,b)[0]:return [a,b],'joint_linear'
 for mid in anchors[::3]:
  if r.edge(a,mid)[0] and r.edge(mid,b)[0]:return [a,mid,b],'checked_portal'
 path=rrt(a,b,seconds=8)
 if path is None:
  key='prechecked_entry_fallback' if np.max(abs(a-start))<1e-7 else 'prechecked_exit_fallback'
  path=[np.array(q) for q in p[key]]
  assert np.max(abs(path[0]-a))<1e-7 and np.max(abs(path[-1]-b))<1e-7
 assert path is not None,'No bounded background start/parking connection'
 assert all(r.edge(a,b)[0] for a,b in zip(path[:-1],path[1:]))
 return path,'bounded_rrt'
a,am=connect(start,np.array(p['captures'][0]['q_rad']));b,bm=connect(np.array(p['captures'][-1]['q_rad']),home)
entry={'method':am,'control_q_rad':[x.tolist() for x in a]};exit={'method':bm,'control_q_rad':[x.tolist() for x in b]};segments=[entry]+p['legs']+[exit]
dense=[];waypoints=[];duration=0.;smallest=1.;maxstep=0.
for si,seg in enumerate(segments):
 control=seg['control_q_rad'];fine=[np.array(control[0])]
 for a,b in zip(control[:-1],control[1:]):
  a=np.array(a);b=np.array(b);n=max(1,int(np.ceil(max(np.max(abs(b-a))/np.radians(25),abs(b[5]-a[5])/np.radians(20)))))
  fine.extend(a+(b-a)*t for t in np.linspace(0,1,n+1)[1:])
 for wi,(a,b) in enumerate(zip(fine[:-1],fine[1:])):
  n=max(2,int(np.ceil(np.max(abs(b-a))/.005))+1)
  for t in np.linspace(0,1,n):
   q=a+(b-a)*t;ok,info=r.check(q);assert ok,(si,info);smallest=min(smallest,info['smallest_scaled_singular_value']);dense.append({'q_rad':q.tolist(),'camera_position_m':r.camera_pose()[:3,3].tolist(),'segment':si})
  ci=si if si<len(p['captures']) and wi==len(fine)-2 else None;waypoints.append({'q_rad':b.tolist(),'capture_index':ci,'segment':si})
  d=float(np.max(abs(b-a)));speed=POLICY['first_move_speed_rad_s'] if len(waypoints)==1 else POLICY['speed_rad_s'];acc=POLICY['acceleration_rad_s2'];duration+=2*np.sqrt(d/acc) if d<speed*speed/acc else d/speed+speed/acc;maxstep=max(maxstep,float(np.degrees(d)))
p.update(schema_version='background_300_bounded_provisional_v5',path_dense=dense,entry=entry,exit=exit,execution_waypoints=waypoints,measured_resume_start_q_rad=start.tolist(),start_state_is_predicted=True,motion_policy=POLICY,motion_policy_sha256=hashlib.sha256((ROOT/'inputs/motion_policy.json').read_bytes()).hexdigest(),timing={'speed_rad_s':POLICY['speed_rad_s'],'acceleration_rad_s2':POLICY['acceleration_rad_s2'],'first_move_speed_rad_s':POLICY['first_move_speed_rad_s'],'settle_s_per_capture':.2,'blend_radius_m':0.,'estimated_motion_plus_settle_s':duration+.2*len(p['captures'])},parking_q_rad=home.tolist(),parking_added_wrist3_turns=0,hardware_execution=False,scene_stage='provisional six target objects removed; user removal not yet confirmed',approval={'phase':'background','status':'awaiting_object_removal_current_start_and_user_confirmation'})
p['summary'].update(status='provisional_background_offline_passed',path_configuration_samples=len(dense),planned_capture_views=len(p['captures']),camera_path_length_m=float(np.linalg.norm(np.diff(np.array([d['camera_position_m'] for d in dense]),axis=0),axis=1).sum()))
file=OUT/'camera_scan_plan.json';file.write_text(json.dumps(p,ensure_ascii=False,indent=2)+'\n')
H=np.array(json.loads((ROOT/'inputs/handeye.json').read_text())['T_parent_camera']);requests={'captures':[],'control_waypoints':[start.tolist()]+[w['q_rad'] for w in waypoints]}
for v in p['captures']:
 T=np.array(v['T_base_camera'])@np.linalg.inv(H);requests['captures'].append({'capture_index':v['sequence'],'q_rad':v['q_rad'],'flange_pose':np.r_[T[:3,3],Rotation.from_matrix(T[:3,:3]).as_rotvec()].tolist()})
(OUT/'controller_check_requests.json').write_text(json.dumps(requests))
audit={'status':'provisional_offline_passed','captures':len(p['captures']),'path_samples':len(dense),'waypoints':len(waypoints),'minimum_scaled_singular_value':smallest,'maximum_joint_command_deg':maxstep,'wrist3_offset_range_deg':np.degrees([min(d['q_rad'][5] for d in dense)-POLICY['wrist3_reference_rad'],max(d['q_rad'][5] for d in dense)-POLICY['wrist3_reference_rad']]).tolist(),'parking_added_turns':0,'region_counts':dict(collections.Counter(v['region'] for v in p['captures'])),'estimated_motion_plus_settle_min':(duration+.2*len(p['captures']))/60,'plan_sha256':hashlib.sha256(file.read_bytes()).hexdigest(),'required_clearance_mm':40,'requires_before_execution':['user removes six target objects and confirms','observe cleared scene and verify fixtures/reference unchanged','measure actual start; check/update only its connection if necessary','controller IK and safety validation','user confirms this background trajectory']}
(OUT/'final_audit.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2)+'\n')
print('BACKGROUND_PROVISIONAL_READY',json.dumps(audit),flush=True)
