from pathlib import Path
import json,hashlib,time,os,sys,shutil,traceback,datetime,urllib.error,csv
import run_object_capture as io
ROOT=io.ROOT;PHASE=io.PHASE;SCAN=io.SCAN;OUT=ROOT/'planning/objects_v4/outputs'
def request(command,**kw):
 try:return io.post(command,**kw)
 except urllib.error.HTTPError as e:
  detail=e.read().decode();raise RuntimeError('Device response '+str(e.code)+': '+detail) from e
def run():
 (PHASE/'motion_v4').mkdir(exist_ok=True)
 source=(OUT/'execution_plan.json').read_bytes();plan=json.loads(source);sha_full=hashlib.sha256(source).hexdigest();audit=json.loads((OUT/'final_audit.json').read_text());ctrl=json.loads((OUT/'controller_audit.json').read_text())
 assert ctrl['status']=='passed' and ctrl['plan_sha256']==audit['plan_sha256']==sha_full
 policy_raw=(ROOT/'device_io/motion_policy.json').read_bytes();assert hashlib.sha256(policy_raw).hexdigest()==plan['motion_policy_sha256']
 states=[json.loads(x) for x in (SCAN/'states.jsonl').read_text().splitlines()];committed_start=len(states);offset=plan['dataset_start_index'];assert offset==278 and committed_start>=offset
 resuming='--resume' in sys.argv
 assert resuming or committed_start==offset
 assert [x['stop'] for x in states]==list(range(committed_start))
 metas={}
 for role in ['wrist','fixed']:
  metas[role]=json.loads((SCAN/role/'meta.json').read_text());assert metas[role]['frames']==committed_start
  with (SCAN/role/'index.csv').open() as f:assert len(list(csv.DictReader(f)))==committed_start
  for stream in ['color','depth']:
   assert len(list((SCAN/role/stream).glob('*.png')))==committed_start,'Unexpected uncommitted image; preserve and inspect before resume'
 for row in states:
  for file in row['files']:
   name=file['name']
   if name=='sample.json':p=SCAN/'samples'/f"{row['stop']:06d}.json"
   else:
    role,stream=name.removesuffix('.png').split('_');p=SCAN/role/stream/f"{row['stop']:06d}.png"
   assert hashlib.sha256(p.read_bytes()).hexdigest()==file['sha256'],('Existing committed data changed',p)
 runtime={k:v for k,v in plan.items() if k not in ['path_dense','segments','coverage','summary']}
 runtime['full_offline_plan_sha256']=sha_full;runtime_raw=json.dumps(runtime,ensure_ascii=False,indent=2)+'\n';sha_runtime=hashlib.sha256(runtime_raw.encode()).hexdigest()
 os.environ['AUTO_COLLECT_EXECUTION_SHA']=sha_runtime;os.environ['AUTO_COLLECT_EXECUTION_VERSION']='bounded_v4'
 version=PHASE/'plan_versions';version.mkdir(exist_ok=True);io.atomic(version/'bounded_v4_full.json',source);io.atomic(version/'bounded_v4_runtime.json',runtime_raw.encode())
 io.js(version/'bounded_v4_review.json',{'approved':True,'user_instruction':'搞定了你就继续接着跑','full_plan_sha256':sha_full,'runtime_sha256':sha_runtime,'motion_policy':plan['motion_policy'],'controller_audit':ctrl['plan_sha256'],'starts_at_dataset_index':278,'recorded_at_utc':io.now()})
 prep=request('prepare_scan');io.js(ROOT/'device_io/scan_camera_settings.json',prep)
 current=request('state');assert current['state']['robot_mode']==7 and current['state']['safety_mode']==1
 start_waypoint=0;resume_args={};motion_count_base=332
 if resuming:
  saved=json.loads((PHASE/'progress.json').read_text());assert saved['status']=='stopped_on_error' and saved['captured']==committed_start
  j=saved['last_completed_waypoint'];assert j is not None
  last_saved=json.loads((PHASE/'motion_v4'/f'{j:06d}.json').read_text());start_waypoint=j+1
  expected=offset+sum(w['capture_index'] is not None for w in plan['execution_waypoints'][:start_waypoint]);assert expected==committed_start,('Uncommitted capture requires separate recovery',expected,committed_start)
  resume_args={'resume_completed_waypoint':j};motion_count_base=last_saved['motion_count']
 request('arm_scan',plan=runtime,execution_json=runtime_raw,execution_sha256=sha_runtime,approval={'approved':True},controller_check_passed=True,motion_count_base=motion_count_base,**resume_args)
 status=json.loads((ROOT/'run_status.json').read_text());status.update(status='running',stage='objects_capture',execution_version='bounded_v4',execution_sha256=sha_runtime,object_plan_approved=True,controller_plan_check_complete=True,device_bridge_running=True,object_capture_count=committed_start);io.js(ROOT/'run_status.json',status)
 started=time.monotonic();last=None
 io.js(PHASE/'progress.json',{'status':'running','version':'bounded_v4','captured':committed_start,'target':452,'elapsed_s':0,'updated_at_utc':io.now()})
 print(json.dumps({'event':'BOUNDED_CAPTURE_STARTED','already_saved':committed_start,'remaining':452-committed_start,'runtime_sha256':sha_runtime}),flush=True)
 try:
  for j in range(start_waypoint,len(plan['execution_waypoints'])):
   w=plan['execution_waypoints'][j]
   motion=request('move_scan',execution_sha256=sha_runtime,waypoint_index=j);io.js(PHASE/'motion_v4'/f'{j:06d}.json',motion);last=motion
   if w['capture_index'] is not None:
    local=w['capture_index'];i=offset+local;assert i==len(states);cap=plan['captures'][local]
    row=io.capture_to_scan(i,cap,motion,metas);states.append(row)
    progress={'status':'running','version':'bounded_v4','captured':len(states),'target':452,'completed_waypoint':j,'total_waypoints':len(plan['execution_waypoints']),'elapsed_s':time.monotonic()-started,'last_target':cap['target'],'last_pose_error':row['planned_pose_error'],'last_quality':row['quality'],'updated_at_utc':io.now()}
    io.js(PHASE/'progress.json',progress)
    if len(states)%10==0:
     status['object_capture_count']=len(states);status['hardware_motion_commands_sent']=motion['motion_count'];io.js(ROOT/'run_status.json',status)
     print(json.dumps({'event':'capture_progress',**progress}),flush=True)
  request('disarm_scan')
  assert len(states)==452
  for role,meta in metas.items():
   for stream in ['color','depth']:assert len(list((SCAN/role/stream).glob('*.png')))==452
   with (SCAN/role/'index.csv').open() as f:assert len(list(csv.DictReader(f)))==452
   meta['capture_complete']=True;io.js(SCAN/role/'meta.json',meta)
  assert len((SCAN/'states.jsonl').read_text().splitlines())==452
  io.js(PHASE/'trajectory.json',{'source':'measured controller states; controller active TCP offset verified zero','T_parent_camera':io.HAND.tolist(),'samples':[{'stop':s['stop'],'q_rad':s['state_before']['q_rad'],'tcp_base_m_rad':s['state_before']['tcp_base_m_rad'],'T_base_camera':s['T_base_wrist_camera'],'execution_version':s.get('execution_version','original_v1')} for s in states]})
  summary={'status':'complete','target_frames':452,'stops':452,'bounded_segment_duration_s':time.monotonic()-started,'execution_segments':[{'version':'original_v1','frames':27},{'version':'bounded_v2','frames':251,'plan_sha256':plan['source_execution_plan_sha256']},{'version':'bounded_v4','frames':174,'plan_sha256':sha_full,'runtime_sha256':sha_runtime}],'motion_policy':plan['motion_policy'],'cameras':[{'path':str(SCAN/role),'ok':True,'problems':[],'frames':meta['frames'],'bytes':meta['bytes_written'],'device':meta['device']} for role,meta in metas.items()],'alignment':{'state_rows':452,'image_state_mapping_verified':True,'stationary_capture_verified':True,'hardware_synchronized':False},'extrinsics_status':'wrist_existing_handeye_locally_verified; fixed_not_calibrated','T_tcp_wrist_camera':io.HAND.tolist(),'T_base_fixed_camera':None,'all_received_png_hashes_verified':True,'all_png_shapes_and_dtypes_verified':True,'parking_completed':True,'parking_added_wrist3_turns':0,'state_at_end':last['state_after'],'completed_at_utc':io.now()}
  io.js(SCAN/'summary.json',summary);io.js(PHASE/'progress.json',{'status':'complete','captured':452,'target':452,'elapsed_s':time.monotonic()-started,'updated_at_utc':io.now()})
  status.update(status='waiting_for_object_removal',stage='objects_complete',object_capture_count=452,hardware_motion_commands_sent=last['motion_count']);io.js(ROOT/'run_status.json',status)
  print(json.dumps({'event':'OBJECT_CAPTURE_COMPLETE','captures':452,'bounded_duration_s':time.monotonic()-started}),flush=True)
 except BaseException as e:
  failure={'status':'stopped_on_error','version':'bounded_v4','captured':len(states),'error':repr(e),'traceback':traceback.format_exc(),'last_completed_waypoint':last['waypoint_index'] if last else None,'updated_at_utc':io.now()}
  try:failure['device_motion_failure']=request('last_motion_failure')
  except Exception as extra:failure['device_error_read']=repr(extra)
  io.js(PHASE/'progress.json',failure);status.update(status='stopped_on_error',stage='objects_capture',object_capture_count=len(states),error=repr(e));io.js(ROOT/'run_status.json',status);print(json.dumps(failure),flush=True);raise
if __name__=='__main__':run()
