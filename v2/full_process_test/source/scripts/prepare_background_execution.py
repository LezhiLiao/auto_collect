from pathlib import Path
import sys,json,numpy as np,hashlib,math
ROOT=Path(__file__).resolve().parents[1];D=ROOT/'planning/background_300';OUT=D/'outputs'
sys.path.insert(0,str(D/'scripts'));from safe_robot_model import Robot,POLICY
assert json.loads((ROOT/'objects/progress.json').read_text())['status']=='complete'
clear=json.loads((ROOT/'background/clearance_record.json').read_text());assert clear['objects_removed'] and clear['fixed_geometry_unchanged'] and clear['scene_model_matches_observation']
obs=json.loads((ROOT/'background/clearance_observation.json').read_text());q0=np.array(obs['device_state']['state']['q_rad']);r=Robot();assert r.check(q0)[0]
file=OUT/'camera_scan_plan.json';raw=file.read_bytes();p=json.loads(raw);audit=json.loads((OUT/'final_audit.json').read_text());oldsha=hashlib.sha256(raw).hexdigest();assert audit['plan_sha256']==oldsha
old_start=np.array(p['measured_resume_start_q_rad']);control=[q0]+[np.array(q) for q in p['entry']['control_q_rad'][1:]]
dense=[];waypoints=[];smallest=1.;fine=[control[0]]
for a,b in zip(control[:-1],control[1:]):
 assert r.edge(a,b)[0],'Actual background entry fails bounded geometry/singularity check'
 n=max(1,int(np.ceil(max(np.max(abs(b-a))/np.radians(25),abs(b[5]-a[5])/np.radians(20)))));fine.extend(a+(b-a)*t for t in np.linspace(0,1,n+1)[1:])
for wi,(a,b) in enumerate(zip(fine[:-1],fine[1:])):
 n=max(2,int(np.ceil(np.max(abs(b-a))/.005))+1)
 for t in np.linspace(0,1,n):
  q=a+(b-a)*t;ok,info=r.check(q);assert ok;smallest=min(smallest,info['smallest_scaled_singular_value']);dense.append({'q_rad':q.tolist(),'camera_position_m':r.camera_pose()[:3,3].tolist(),'segment':0})
 waypoints.append({'q_rad':b.tolist(),'capture_index':0 if wi==len(fine)-2 else None,'segment':0})
p['path_dense']=dense+[x for x in p['path_dense'] if x['segment']!=0];p['execution_waypoints']=waypoints+[x for x in p['execution_waypoints'] if x['segment']!=0];p['entry']['control_q_rad']=[x.tolist() for x in control];p['measured_resume_start_q_rad']=q0.tolist();p['start_state_is_predicted']=False;p['measured_start_change_rad']=float(np.max(abs(q0-old_start)));p['reviewed_provisional_plan_sha256']=oldsha;p['scene_stage']='Six targets and lighting probe removed and observed; board and fixed geometry retained; collision model updated';p['approval']['status']='awaiting_final_execution_record_after_controller_validation'
p['scene_model_sha256']=clear['model_change']['new_model_sha256'];p['scene_model_update']=clear['model_change']
p['summary'].update(status='cleared_background_actual_entry_checked',path_configuration_samples=len(p['path_dense']))
duration=0.;prev=q0
for i,w in enumerate(p['execution_waypoints']):
 d=float(np.max(abs(np.array(w['q_rad'])-prev)));v=POLICY['first_move_speed_rad_s'] if i==0 else POLICY['speed_rad_s'];a=POLICY['acceleration_rad_s2'];duration+=2*np.sqrt(d/a) if d<v*v/a else d/v+v/a;prev=np.array(w['q_rad'])
p['timing']['estimated_motion_plus_settle_s']=duration+.2*len(p['captures']);file.write_text(json.dumps(p,ensure_ascii=False,indent=2)+'\n')
audit.update(status='actual_entry_offline_passed_controller_pending',plan_sha256=hashlib.sha256(file.read_bytes()).hexdigest(),path_samples=len(p['path_dense']),waypoints=len(p['execution_waypoints']),minimum_scaled_singular_value=min(smallest,audit['minimum_scaled_singular_value']),actual_start_delta_rad=p['measured_start_change_rad'],provisional_plan_sha256=oldsha)
(OUT/'final_audit.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2)+'\n');req=json.loads((OUT/'controller_check_requests.json').read_text());req['control_waypoints']=[q0.tolist()]+[w['q_rad'] for w in p['execution_waypoints']];(OUT/'controller_check_requests.json').write_text(json.dumps(req))
print('BACKGROUND_ENTRY_UPDATED',json.dumps({'delta_rad':p['measured_start_change_rad'],'plan_sha256':audit['plan_sha256'],'entry_samples':len(dense)}))
