"""Server-owned execution and dataset writer. Device host buffers RAM only."""
from pathlib import Path
import json,os,time,hashlib,urllib.request,urllib.error,csv,sys,traceback,shutil,datetime
import numpy as np,cv2
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'planning/objects/outputs';BRIDGE='http://127.0.0.1:48591'
PHASE=ROOT/'objects';SCAN=PHASE/'scan'
def now():return datetime.datetime.now(datetime.timezone.utc).isoformat()
def atomic(p,raw):
 p.parent.mkdir(parents=True,exist_ok=True);tmp=p.with_name(p.name+'.part')
 with tmp.open('wb') as f:f.write(raw);f.flush();os.fsync(f.fileno())
 os.replace(tmp,p)
def js(p,obj):atomic(p,(json.dumps(obj,ensure_ascii=False,indent=2)+'\n').encode())
class DeviceError(RuntimeError):
 def __init__(self,command,status,payload):
  self.command=command;self.status=status;self.payload=payload
  super().__init__('Device '+command+' HTTP '+str(status)+': '+json.dumps(payload,ensure_ascii=False))
def post(command,**kw):
 if command in ['arm_scan','move_scan']:
  hold=ROOT/'device_io/execution_hold.json'
  if hold.exists() and json.loads(hold.read_text()).get('active'):
   raise RuntimeError('Execution held: '+hold.read_text())
 data=json.dumps(dict(command=command,**kw),separators=(',',':')).encode()
 req=urllib.request.Request(BRIDGE+'/',data=data,headers={'Content-Type':'application/json'})
 try:
  with urllib.request.urlopen(req,timeout=100) as resp:return json.load(resp)
 except urllib.error.HTTPError as e:
  raw=e.read().decode(errors='replace')
  try:payload=json.loads(raw)
  except ValueError:payload={'raw':raw}
  record={'time_utc':now(),'command':command,'http_status':e.code,'response':payload}
  with (ROOT/'reports/device_errors.jsonl').open('a') as f:f.write(json.dumps(record,ensure_ascii=False)+'\n');f.flush();os.fsync(f.fileno())
  raise DeviceError(command,e.code,payload) from e
def retrieve(destination,files):
 for item in files:
  name=item['name']
  with urllib.request.urlopen(BRIDGE+'/blob/'+name,timeout=30) as resp:raw=resp.read(32*1024**2)
  assert len(raw)==item['bytes'] and hashlib.sha256(raw).hexdigest()==item['sha256'],('transfer_integrity',name)
  atomic(destination(name),raw)
def raw_capture(directory):
 result=post('capture');retrieve(lambda n:directory/n,result['files']);post('release')
 return result,json.loads((directory/'sample.json').read_text())
def preflight():
 prep=post('prepare_scan');js(ROOT/'device_io/scan_camera_settings.json',prep)
 result,sample=raw_capture(PHASE/'preflight')
 quality={}
 for role in ['wrist','fixed']:
  im=cv2.imread(str(PHASE/'preflight'/f'{role}_color.png'));dep=cv2.imread(str(PHASE/'preflight'/f'{role}_depth.png'),cv2.IMREAD_UNCHANGED)
  assert im is not None and dep is not None and dep.dtype==np.uint16
  gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY);assert gray.std()>3,'Blank camera image'
  quality[role]={'mean_luma':float(gray.mean()),'std_luma':float(gray.std()),'laplacian_variance':float(cv2.Laplacian(gray,cv2.CV_64F).var()),'valid_depth_fraction':float((dep>0).mean()),'board_detected':sample['cameras'][role]['board'].get('detected',False)}
 js(PHASE/'preflight/report.json',{'status':'passed','quality':quality,'sensor_settings':prep,'files':result['files']})
 print(json.dumps({'event':'preflight_passed','quality':quality}),flush=True)
 return prep
HAND=np.array(json.loads((ROOT/'planning/objects/inputs/handeye.json').read_text())['T_parent_camera'])
def camera_pose(s):
 pose=s['tcp_base_m_rad'];T=np.eye(4);T[:3,:3]=Rotation.from_rotvec(pose[3:]).as_matrix();T[:3,3]=pose[:3]
 return T@HAND
HEAD=['frame','index','host_ts_ns','color_device_ts_ms','color_frame_number','color_exposure','color_gain','depth_device_ts_ms','depth_frame_number','depth_exposure','depth_gain']
def camera_meta(role,rec,settings):
 color=rec['color_intrinsics'];depth=rec['depth_intrinsics'];ext=rec['depth_to_color']
 extr={'rotation':ext['rotation_column_major'],'translation_m':ext['translation_m'],'rotation_storage':'column_major'}
 return {'device_name':role,'streams':{'color':{'file':'color/%06d.png','intrinsics':color},'depth':{'file':'depth/%06d.png','intrinsics':depth,'units_m':rec['depth_units_m'],'units_note':'raw uint16 value * units_m = metres'}},'extrinsics':{'depth_to_color':extr},'calibration':{'color':color,'depth':depth,'depth_to_color':extr,'depth_units_m':rec['depth_units_m']},'device':rec['device'],'locked_sensor_settings':settings[role],'capture_params':{'fps':15,'color_encoding':'png','align_depth_to_color':False},'start_host_ts_ns':rec['host_arrival_ns'],'frames':0,'bytes_written':0,'capture_complete':False,'extrinsics_status':'existing_handeye_locally_verified' if role=='wrist' else 'not_calibrated','T_parent_camera':HAND.tolist() if role=='wrist' else None,'T_base_fixed_camera':None,'time_sync':'devices not hardware synchronized; individual device clocks and host receipt times preserved'}
def capture_to_scan(i,cap,motion,metas):
 result=post('capture')
 def dest(n):
  if n=='sample.json':return SCAN/'samples'/f'{i:06d}.json'
  role,stream=n.removesuffix('.png').split('_');return SCAN/role/stream/f'{i:06d}.png'
 retrieve(dest,result['files'])
 sample=json.loads((SCAN/'samples'/f'{i:06d}.json').read_text());stats={};frames={}
 for role,rec in sample['cameras'].items():
  im=cv2.imread(str(SCAN/role/'color'/f'{i:06d}.png'));dep=cv2.imread(str(SCAN/role/'depth'/f'{i:06d}.png'),cv2.IMREAD_UNCHANGED)
  assert im is not None and im.dtype==np.uint8 and list(im.shape)==[720,1280,3],('invalid_color',role,i)
  assert dep is not None and dep.dtype==np.uint16 and list(dep.shape)==[720,1280],('invalid_depth',role,i)
  gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY);std=float(gray.std());assert std>3,('blank_image',role,i)
  stats[role]={'luma_mean':float(gray.mean()),'luma_std':std,'laplacian_variance':float(cv2.Laplacian(gray,cv2.CV_64F).var()),'valid_depth_fraction':float((dep>0).mean())}
  before=rec['state_before'];after=rec['state_after'];assert max(abs(a-b) for a,b in zip(before['q_rad'],after['q_rad']))<.001
  assert before['safety_mode']==after['safety_mode']==1
  if role not in metas:
   settings=json.loads((ROOT/'device_io/scan_camera_settings.json').read_text())['locked_sensor_settings']
   metas[role]=camera_meta(role,rec,settings)
   with (SCAN/role/'index.csv').open('x',newline='') as f:csv.writer(f).writerow(HEAD)
  c=rec['color'];d=rec['depth']
  row=[i,c['frame_number'],rec['host_arrival_ns'],c['timestamp_ms'],c['frame_number'],c.get('actual_exposure'),c.get('gain_level'),d['timestamp_ms'],d['frame_number'],d.get('actual_exposure'),d.get('gain_level')]
  with (SCAN/role/'index.csv').open('a',newline='') as f:csv.writer(f).writerow(row);f.flush()
  metas[role]['frames']=i+1;metas[role]['end_host_ts_ns']=rec['host_arrival_ns'];metas[role]['bytes_written']+=sum(x['bytes'] for x in result['files'] if x['name'].startswith(role+'_'));js(SCAN/role/'meta.json',metas[role])
  frames[role]={'index':c['frame_number'],'color_device_ts_ms':c['timestamp_ms'],'depth_device_ts_ms':d['timestamp_ms'],'color_timestamp_domain':c['timestamp_domain'],'depth_timestamp_domain':d['timestamp_domain'],'host_arrival_ns':rec['host_arrival_ns'],'color_exposure_us':c.get('actual_exposure'),'depth_exposure_us':d.get('actual_exposure'),'freshness_method':'four frame-set queue drains after joint settling; no hardware synchronization claimed','stationary_host_observation_window_ns':[before['host_read_start_ns'],after['host_read_end_ns']]}
 before=sample['cameras']['wrist']['state_before'];after=sample['cameras']['fixed']['state_after'];actual=camera_pose(before);target=np.array(cap['T_base_camera'])
 err={'max_joint_deg':float(np.degrees(max(abs(a-b) for a,b in zip(before['q_rad'],cap['q_rad'])))),'camera_translation_mm':float(np.linalg.norm(actual[:3,3]-target[:3,3])*1000),'camera_rotation_deg':float(np.degrees(Rotation.from_matrix(actual[:3,:3].T@target[:3,:3]).magnitude()))}
 assert err['max_joint_deg']<.06 and err['camera_translation_mm']<6 and err['camera_rotation_deg']<1,('capture_pose_error',err)
 row={'execution_sha256':os.environ.get('AUTO_COLLECT_EXECUTION_SHA'),'execution_version':os.environ.get('AUTO_COLLECT_EXECUTION_VERSION','original_v1'),'stop':i,'trajectory_sample':i,'capture_retries':0,'stationary_since_host_ns':motion['stationary_since_host_ns'],'state_before':before,'state_after':after,'planned_pose_error':err,'frames':frames,'T_base_wrist_camera':actual.tolist(),'T_base_fixed_camera':None,'target':cap['target'],'quality':stats,'files':result['files'],'motion_waypoint':motion['waypoint_index']}
 with (SCAN/'states.jsonl').open('a') as f:f.write(json.dumps(row,separators=(',',':'))+'\n');f.flush();os.fsync(f.fileno())
 post('release');return row
def run():
 PHASE.mkdir(exist_ok=True)
 if '--preflight' in sys.argv:preflight();return
 raw=(OUT/'execution_plan.json').read_text();plan=json.loads(raw);sha=hashlib.sha256(raw.encode()).hexdigest();audit=json.loads((OUT/'controller_audit.json').read_text());original=json.loads((OUT/'final_audit.json').read_text())
 assert audit['status']=='passed' and audit['plan_sha256']==plan['original_plan_sha256']==original['plan_sha256']
 resuming='--resume' in sys.argv
 assert resuming or not (SCAN/'states.jsonl').exists(),'Existing capture data requires --resume'
 assert (PHASE/'preflight/report.json').exists(),'Run camera preflight once first'
 for role in ['wrist','fixed']:
  for stream in ['color','depth']:(SCAN/role/stream).mkdir(parents=True,exist_ok=True)
 js(PHASE/'review_record.json',{'approved':True,'phase':'objects','approved_at_utc':now(),'user_instruction':plan['approval']['user_instruction'],'reviewed_plan_sha256':plan['original_plan_sha256'],'execution_sha256':sha,'changes':'user-authorized speed increase and measured start connection; same 452 reviewed camera viewpoints','controller_audit':str(OUT/'controller_audit.json')})
 atomic(PHASE/'planned_trajectory.json',raw.encode());shutil.copyfile(ROOT/'scene/scene_boxes.json',PHASE/'scene_snapshot.json');shutil.copyfile(OUT/'controller_audit.json',PHASE/'plan_check_report.json')
 status=json.loads((ROOT/'run_status.json').read_text());status.update(status='running',stage='objects_capture',object_plan_approved=True,controller_plan_check_complete=True,execution_sha256=sha,device_bridge_running=True,device_bridge_process_session=12210,execution_speed_rad_s=1.,execution_acceleration_rad_s2=1.4);js(ROOT/'run_status.json',status)
 states=[];metas={};last=None;start_waypoint=0;pending=None
 if resuming:
  states=[json.loads(line) for line in (SCAN/'states.jsonl').read_text().splitlines()];count=len(states)
  previous=json.loads((PHASE/'progress.json').read_text());assert previous['status']=='stopped_on_error' and previous['captured']==count
  last=json.loads((PHASE/'motion'/f"{previous['last_completed_waypoint']:06d}.json").read_text());start_waypoint=last['waypoint_index']+1
  assert last['capture_index']==count,'Only resume a completed movement with an uncommitted capture'
  interrupted=PHASE/'interrupted_capture_001';interrupted.mkdir(exist_ok=False)
  for role in ['wrist','fixed']:
   for stream in ['color','depth']:
    for file in (SCAN/role/stream).glob('*'):
     if int(file.name.split('.')[0])>=count:
      dest=interrupted/role/stream/file.name;dest.parent.mkdir(parents=True,exist_ok=True);file.rename(dest)
   meta=json.loads((SCAN/role/'meta.json').read_text());assert meta['frames']==count
   metas[role]=meta
   with (SCAN/role/'index.csv').open() as f:assert len(list(csv.DictReader(f)))==count
  for row in states:
   for file in row['files']:
    name=file['name']
    if name=='sample.json':path=SCAN/'samples'/f"{row['stop']:06d}.json"
    else:
     role,stream=name.removesuffix('.png').split('_');path=SCAN/role/stream/f"{row['stop']:06d}.png"
    assert hashlib.sha256(path.read_bytes()).hexdigest()==file['sha256'],('resume_existing_hash',path)
  for file in (SCAN/'samples').glob('*.json'):
   if int(file.stem)>=count:(interrupted/'samples').mkdir(exist_ok=True);file.rename(interrupted/'samples'/file.name)
  prep=post('prepare_scan');js(ROOT/'device_io/scan_camera_settings.json',prep)
  post('arm_scan',plan=plan,execution_json=raw,execution_sha256=sha,approval={'approved':True},controller_check_passed=True,resume_completed_waypoint=last['waypoint_index'],motion_count_base=last['motion_count'])
  pending=last
  print(json.dumps({'event':'RESUME_EXISTING_DATA_VERIFIED','committed_views':count,'recapture_at_current_waypoint':last['waypoint_index']}),flush=True)
 else:
  post('arm_scan',plan=plan,execution_json=raw,execution_sha256=sha,approval={'approved':True},controller_check_passed=True)
 t0=time.monotonic()
 try:
  if pending is not None:
   i=pending['capture_index'];states.append(capture_to_scan(i,plan['captures'][i],pending,metas))
  for j in range(start_waypoint,len(plan['execution_waypoints'])):
   w=plan['execution_waypoints'][j]
   motion=post('move_scan',execution_sha256=sha,waypoint_index=j);js(PHASE/'motion'/f'{j:06d}.json',motion);last=motion
   if w['capture_index'] is not None:
    i=w['capture_index'];assert i==len(states);row=capture_to_scan(i,plan['captures'][i],motion,metas);states.append(row)
    progress={'status':'running','captured':len(states),'target':len(plan['captures']),'completed_waypoint':j,'total_waypoints':len(plan['execution_waypoints']),'elapsed_s':time.monotonic()-t0,'last_target':plan['captures'][i]['target'],'last_pose_error':row['planned_pose_error'],'last_quality':row['quality'],'updated_at_utc':now()}
    js(PHASE/'progress.json',progress)
    if i%10==0:print(json.dumps({'event':'capture_progress',**progress}),flush=True)
  post('disarm_scan')
  for role,meta in metas.items():
   for stream in ['color','depth']:assert len(list((SCAN/role/stream).glob('*.png')))==len(plan['captures'])
   meta['capture_complete']=True;js(SCAN/role/'meta.json',meta)
  assert len(states)==len(plan['captures'])==452
  js(PHASE/'trajectory.json',{'source':'measured controller states; zero active TCP verified before registration','T_parent_camera':HAND.tolist(),'samples':[{'stop':s['stop'],'q_rad':s['state_before']['q_rad'],'tcp_base_m_rad':s['state_before']['tcp_base_m_rad'],'T_base_camera':s['T_base_wrist_camera']} for s in states]})
  summary={'status':'complete','target_frames':len(plan['captures']),'stops':len(states),'duration_s':time.monotonic()-t0,'execution_sha256':sha,'cameras':[{'path':str(SCAN/role),'ok':True,'problems':[],'frames':meta['frames'],'bytes':meta['bytes_written'],'device':meta['device']} for role,meta in metas.items()],'alignment':{'state_rows':len(states),'image_state_mapping_verified':True,'stationary_capture_verified':True,'hardware_synchronized':False},'extrinsics_status':'wrist_existing_handeye_locally_verified; fixed_not_calibrated','T_tcp_wrist_camera':HAND.tolist(),'T_base_fixed_camera':None,'all_received_png_hashes_verified':True,'all_png_shapes_and_dtypes_verified':True,'parking_completed':True,'parking_wrist3_winding_offset_rad':plan['exit']['joint_winding_offset_rad'][5],'state_at_end':last['state_after'],'completed_at_utc':now()}
  js(SCAN/'summary.json',summary);js(PHASE/'progress.json',{'status':'complete','captured':len(states),'target':452,'elapsed_s':time.monotonic()-t0,'updated_at_utc':now()})
  status.update(status='waiting_for_object_removal',stage='objects_complete',object_capture_count=len(states),hardware_motion_commands_sent=last['motion_count']);js(ROOT/'run_status.json',status);print(json.dumps({'event':'OBJECT_CAPTURE_COMPLETE','captures':len(states),'duration_s':time.monotonic()-t0}),flush=True)
 except BaseException as e:
  failure={'status':'stopped_on_error','captured':len(states),'error':repr(e),'traceback':traceback.format_exc(),'last_completed_waypoint':last['waypoint_index'] if last else None,'updated_at_utc':now()}
  js(PHASE/'progress.json',failure);status.update(status='stopped_on_error',stage='objects_capture',error=repr(e),object_capture_count=len(states));js(ROOT/'run_status.json',status);print(json.dumps(failure),flush=True);raise
if __name__=='__main__':run()
