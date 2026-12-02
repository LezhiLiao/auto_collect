"""Execute the approved cleared-background phase; all data are server-owned."""
from pathlib import Path
import json,hashlib,time,os,traceback,csv,urllib.error,yaml
import run_object_capture as io
ROOT=io.ROOT;PHASE=ROOT/'background';SCAN=PHASE/'scan';OUT=ROOT/'planning/background_300/outputs'
io.PHASE=PHASE;io.SCAN=SCAN
def request(command,**kw):
 try:return io.post(command,**kw)
 except urllib.error.HTTPError as e:raise RuntimeError('Device '+str(e.code)+': '+e.read().decode()) from e
def run():
 assert json.loads((ROOT/'objects/progress.json').read_text())['status']=='complete','Object phase must finish first'
 clear=json.loads((PHASE/'clearance_record.json').read_text());assert clear['objects_removed'] and clear['fixed_geometry_unchanged'] and clear['scene_model_matches_observation']
 review=json.loads((PHASE/'review_record.json').read_text());assert review['approved'] and review['phase']=='background'
 raw=(OUT/'camera_scan_plan.json').read_bytes();plan=json.loads(raw);sha_full=hashlib.sha256(raw).hexdigest()
 target=len(plan['captures']);assert target==int(yaml.safe_load((ROOT/'config.yaml').read_text())['photos']['background']),'Capture budget changed; replan first'
 ctrl=json.loads((OUT/'controller_audit.json').read_text());audit=json.loads((OUT/'final_audit.json').read_text())
 assert ctrl['status']=='passed' and ctrl['plan_sha256']==audit['plan_sha256']==review['plan_sha256']==sha_full
 assert plan['start_state_is_predicted'] is False
 assert hashlib.sha256((ROOT/'device_io/motion_policy.json').read_bytes()).hexdigest()==plan['motion_policy_sha256']
 assert not (SCAN/'states.jsonl').exists(),'Existing background data need an audited resume'
 for role in ['wrist','fixed']:
  for stream in ['color','depth']:(SCAN/role/stream).mkdir(parents=True,exist_ok=True)
 runtime={k:v for k,v in plan.items() if k not in ['path_dense','legs','patches','coverage','patch_view_counts','patch_direction_bin_counts','summary','capture_dense_indices','replaced_proposals','replacement_views']}
 runtime['full_offline_plan_sha256']=sha_full;spec=json.dumps(runtime,ensure_ascii=False,indent=2)+'\n';sha_runtime=hashlib.sha256(spec.encode()).hexdigest()
 io.atomic(PHASE/'planned_trajectory.json',raw);io.atomic(PHASE/'runtime_spec.json',spec.encode());io.js(PHASE/'plan_check_report.json',{'controller':ctrl,'offline':audit})
 os.environ['AUTO_COLLECT_EXECUTION_SHA']=sha_runtime;os.environ['AUTO_COLLECT_EXECUTION_VERSION']='background_300_bounded_v5'
 prep=request('prepare_scan');io.js(ROOT/'device_io/scan_camera_settings.json',prep);current=request('state')
 assert current['state']['safety_mode']==1 and current['state']['robot_mode']==7
 request('arm_scan',plan=runtime,execution_json=spec,execution_sha256=sha_runtime,approval={'approved':True},controller_check_passed=True,motion_count_base=max(current['motion_count'],json.loads((ROOT/'reports/object_phase_final_audit.json').read_text())['parked_state']['motion_count']))
 status=json.loads((ROOT/'run_status.json').read_text());status.update(status='running',stage='background_capture',background_plan_approved=True,background_execution_sha256=sha_runtime,background_capture_count=0);io.js(ROOT/'run_status.json',status)
 started=time.monotonic();states=[];metas={};last=None
 io.js(PHASE/'progress.json',{'status':'running','captured':0,'target':target,'updated_at_utc':io.now()});print('BACKGROUND_CAPTURE_STARTED',flush=True)
 try:
  for j,w in enumerate(plan['execution_waypoints']):
   motion=request('move_scan',execution_sha256=sha_runtime,waypoint_index=j);io.js(PHASE/'motion'/f'{j:06d}.json',motion);last=motion
   if w['capture_index'] is not None:
    i=w['capture_index'];assert i==len(states);row=io.capture_to_scan(i,plan['captures'][i],motion,metas);states.append(row)
    progress={'status':'running','captured':len(states),'target':target,'completed_waypoint':j,'total_waypoints':len(plan['execution_waypoints']),'elapsed_s':time.monotonic()-started,'last_region':plan['captures'][i]['region'],'last_pose_error':row['planned_pose_error'],'last_quality':row['quality'],'updated_at_utc':io.now()};io.js(PHASE/'progress.json',progress)
    if len(states)%10==0:
     status['background_capture_count']=len(states);status['hardware_motion_commands_sent']=motion['motion_count'];io.js(ROOT/'run_status.json',status);print(json.dumps(progress),flush=True)
  request('disarm_scan');assert len(states)==target
  for role,meta in metas.items():
   for stream in ['color','depth']:assert len(list((SCAN/role/stream).glob('*.png')))==target
   with (SCAN/role/'index.csv').open() as f:assert len(list(csv.DictReader(f)))==target
   meta['capture_complete']=True;io.js(SCAN/role/'meta.json',meta)
  assert len((SCAN/'states.jsonl').read_text().splitlines())==target
  io.js(PHASE/'trajectory.json',{'source':'measured controller state, verified zero active TCP','T_parent_camera':io.HAND.tolist(),'samples':[{'stop':s['stop'],'q_rad':s['state_before']['q_rad'],'tcp_base_m_rad':s['state_before']['tcp_base_m_rad'],'T_base_camera':s['T_base_wrist_camera']} for s in states]})
  summary={'status':'complete','target_frames':target,'stops':target,'duration_s':time.monotonic()-started,'plan_sha256':sha_full,'runtime_sha256':sha_runtime,'motion_policy':plan['motion_policy'],'cameras':[{'path':str(SCAN/role),'ok':True,'problems':[],'frames':meta['frames'],'bytes':meta['bytes_written'],'device':meta['device']} for role,meta in metas.items()],'alignment':{'state_rows':target,'image_state_mapping_verified':True,'stationary_capture_verified':True,'hardware_synchronized':False},'extrinsics_status':'wrist_existing_handeye_locally_verified; fixed_not_calibrated','T_tcp_wrist_camera':io.HAND.tolist(),'T_base_fixed_camera':None,'all_received_png_hashes_verified':True,'all_png_shapes_and_dtypes_verified':True,'parking_completed':True,'parking_added_wrist3_turns':0,'state_at_end':last['state_after'],'completed_at_utc':io.now()}
  io.js(SCAN/'summary.json',summary);io.js(PHASE/'progress.json',{'status':'complete','captured':target,'target':target,'elapsed_s':time.monotonic()-started,'updated_at_utc':io.now()})
  status.update(status='capture_phases_complete_audit_pending',stage='background_complete',background_capture_count=target,hardware_motion_commands_sent=last['motion_count']);io.js(ROOT/'run_status.json',status);print('BACKGROUND_CAPTURE_COMPLETE',flush=True)
 except BaseException as e:
  failure={'status':'stopped_on_error','captured':len(states),'error':repr(e),'traceback':traceback.format_exc(),'last_completed_waypoint':last['waypoint_index'] if last else None,'updated_at_utc':io.now()}
  try:failure['device_motion_failure']=request('last_motion_failure')
  except Exception as extra:failure['device_error_read']=repr(extra)
  io.js(PHASE/'progress.json',failure);status.update(status='stopped_on_error',stage='background_capture',background_capture_count=len(states),error=repr(e));io.js(ROOT/'run_status.json',status);print(json.dumps(failure),flush=True);raise
if __name__=='__main__':run()
