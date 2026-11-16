"""Execute a finite, pre-screened physical scan, recording actual states and RGB-D.
Default is offline plan validation. Does not expand/replan a route while moving.
"""
import argparse,json,sys,time,threading,signal,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path('/home/heidashaui/Project/data_collection')
sys.path[:0]=[str(ROOT),str(ROOT/'gello_software')]
from auto_recons.replay_capture import CaptureMotion,_state,_check_safety,_assert_still,_start_cameras,_camera_meta,_fresh_frame,_verify_scan
from gello.cameras.realsense_recorder import EpisodeWriter,verify_episode
HERE=ROOT/'auto_recons/261115_photo_scan_plan'
sys.path.insert(0,str(HERE))
sys.path.insert(0,'/dev/shm/replan_2f85')
from planning_utils import leg as screen_leg

def dump(p,d):p.write_text(json.dumps(d,indent=2))
def pose(v):
 t=np.eye(4);t[:3,:3]=Rotation.from_rotvec(v[3:]).as_matrix();t[:3,3]=v[:3];return t

def move(r,c,goal,center,stopfile):
 start=_state(r);a=np.array(start['q_rad']);b=np.array(goal);_check_safety(r)
 if stopfile.exists():raise RuntimeError('operator stop requested')
 if max(abs(x) for x in start['qd_rad_s'])>.005:raise RuntimeError('robot not stationary before leg')
 ok,audit=screen_leg(a,b)
 if not ok:raise RuntimeError('Live segment failed model screen: '+str(audit))
 if np.max(np.abs(b-a))<.0005:return _state(r),time.time_ns()
 if not c.moveJ(b.tolist(),.03,.08,True):raise RuntimeError('MoveJ rejected')
 deadline=time.monotonic()+float(np.max(np.abs(b-a))/.03)+12;stable=None
 delta=b-a;den=float(delta@delta)
 while time.monotonic()<deadline:
  if stopfile.exists():raise RuntimeError('operator stop requested')
  s=_state(r);q=np.array(s['q_rad']);_check_safety(r)
  alpha=float((q-a)@delta/den);on=a+np.clip(alpha,0,1)*delta
  if np.max(np.abs(q-on))>.004 or alpha<-.01 or alpha>1.01:raise RuntimeError('left screened joint segment')
  if max(abs(x) for x in s['qd_rad_s'])>.065:raise RuntimeError('speed bound exceeded')
  running=c.getAsyncOperationProgressEx().isAsyncOperationRunning()
  good=not running and np.max(np.abs(q-b))<.002 and max(abs(x) for x in s['qd_rad_s'])<.003
  if good:
   stable=stable or time.monotonic()
   if time.monotonic()-stable>1.5:return s,time.time_ns()
  else:stable=None
  time.sleep(.02)
 raise TimeoutError('robot failed to settle')

def main():
 p=argparse.ArgumentParser();p.add_argument('--plan',type=Path,default=HERE/'pilot_plan.json');p.add_argument('--output',type=Path,required=True);p.add_argument('--execute',action='store_true');p.add_argument('--remote-dir');a=p.parse_args()
 plan=json.loads(a.plan.read_text());q0=np.array(plan['live_start']['q_rad']);views=plan['views']
 if not plan['entry_pass']:raise RuntimeError('Entry not validated')
 for v in views:
  q=np.array(v['q_rad'])
  if q.shape!=(6,) or not np.all(np.isfinite(q)) or np.any(abs(q)>np.array([2*np.pi,2*np.pi,np.pi,2*np.pi,2*np.pi,2*np.pi])):raise ValueError('Invalid joint target')
 print('validated',len(views),'finite physical viewpoints; speed 0.03 rad/s',flush=True)
 if not a.execute:return
 if not a.remote_dir or not a.output.resolve().is_relative_to(Path('/dev/shm')):raise ValueError('Execution now requires server destination and RAM buffer; local disk output disabled')
 # Pin the publisher's single-transport uploader ahead of legacy workspace modules.
 sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'hardware'))
 from remote_storage import RemoteStorage
 import socket,rtde_receive,rtde_control
 with socket.socket() as sock:
  sock.settimeout(.3)
  if sock.connect_ex(('127.0.0.1',6001))==0:raise RuntimeError('teleop still active')
 a.output.mkdir(parents=True,exist_ok=False);uploader=RemoteStorage(a.output,a.remote_dir);scan=a.output/'scan';scan.mkdir();dump(a.output/'planned_trajectory.json',plan)
 hand=np.array(json.loads((ROOT/'auto_recons/261115_fresh_calibration/actual_run_01/fresh_handeye_result.json').read_text())['T_tcp_wrist_camera'])
 r=rtde_receive.RTDEReceiveInterface('192.168.10.110');c=None;cameras=[];writers=[];actual=[];done=threading.Event();thread=None;completed=False;count=0;cleanup=[];error=None
 stopfile=a.output/'STOP'
 def log_states():
  while not done.is_set():
   try:actual.append(_state(r))
   except Exception as e:cleanup.append('state_logger: '+str(e));return
   done.wait(.02)
 def capture_stable(number,label,anchor):
  for attempt in range(1,4):
   deadline=time.monotonic()+30;stable=None
   while time.monotonic()<deadline:
    if stopfile.exists():raise RuntimeError('operator stop requested')
    _check_safety(r);s=_state(r)
    dq=float(np.max(np.abs(np.array(s['q_rad'])-anchor['q_rad'])));dx=float(np.linalg.norm(np.array(s['tcp_base_m_rad'][:3])-anchor['tcp_base_m_rad'][:3]))
    if dq>.005 or dx>.002:raise CaptureMotion('Pose drift while waiting to acquire; no automatic reposition')
    good=max(abs(x) for x in s['qd_rad_s'])<.003 and np.linalg.norm(s['tcp_speed_m_rad_s'][:3])<.001
    stable=(stable or time.monotonic()) if good else None
    if stable is not None and time.monotonic()-stable>=2.:break
    time.sleep(.02)
   else:raise TimeoutError('No continuous two-second stationary capture window')
   try:
    capture(number,label,_state(r),time.time_ns());return
   except CaptureMotion as exc:
    with (a.output/'capture_retries.jsonl').open('a') as f:f.write(json.dumps({'frame':number,'attempt':attempt,'reason':str(exc),'time_ns':time.time_ns()})+'\n')
    print('CAPTURE RETRY',number,attempt,str(exc),flush=True)
    if attempt==3:raise
 def capture(number,label,baseline,stationary):
  captures=[_fresh_frame(cam,stationary,r,baseline) for cam in cameras];_assert_still(r,baseline);after=_state(r)
  record={'stop':number,'target':label,'stationary_since_host_ns':stationary,'state_before':baseline,'state_after':after,'T_base_wrist_camera':(pose(after['tcp_base_m_rad'])@hand).tolist(),'frames':{cam.device_name:{'index':fr.index,'color_t_host_ns':int(fr.device_ts_ms['color']*1e6),'depth_t_host_ns':int(fr.device_ts_ms['depth']*1e6),'conservative_exposure_windows_host_ns':windows,'color_exposure_us':fr.exposure.get('color'),'depth_exposure_us':fr.exposure.get('depth')} for cam,(fr,windows) in zip(cameras,captures)}}
  for writer,(fr,_) in zip(writers,captures):writer.write(fr)
  with (scan/'states.jsonl').open('a') as f:f.write(json.dumps(record)+'\n')
  dump(a.output/'progress.json',{'state':'capturing','saved_frames_per_camera':number+1,'planned_frames_per_camera':len(views)+1,'last_target':label,'updated_host_ns':time.time_ns()})
  files=[p for p in a.output.rglob('*') if p.is_file() and p.name!='STOP']
  uploader.sync(files)
  print('REAL CAPTURE + SERVER VERIFIED',number,label,flush=True)
 try:
  start=_state(r);_check_safety(r)
  if np.max(np.abs(np.array(start['q_rad'])-q0))>.001 or max(abs(x) for x in start['qd_rad_s'])>.003:raise RuntimeError('starting pose changed; no automatic repositioning')
  thread=threading.Thread(target=log_states,daemon=True);thread.start()
  cameras=_start_cameras(scan)
  for cam in cameras:
   meta=_camera_meta(cam);meta['extrinsics_status']='fresh_local_handeye' if cam.device_name=='wrist' else 'fixed_extrinsics_not_revalidated'
   if cam.device_name=='wrist':meta['T_tcp_camera']=hand.tolist()
   writers.append(EpisodeWriter(scan/cam.device_name,cam.streams,meta,color_lossless=True).open())
  baseline=_state(r);time.sleep(.5);_assert_still(r,baseline);capture_stable(0,'start_reference',_state(r));count=1
  c=rtde_control.RTDEControlInterface('192.168.10.110')
  for idx,v in enumerate(views):
   print('REAL MOVE',idx+1,'/',len(views),v['target'],flush=True)
   baseline,stationary=move(r,c,v['q_rad'],q0,stopfile)
   capture_stable(count,v['target'],baseline);count+=1
   if idx==2:
    print('WAITING_FOR_IMAGE_REVIEW',flush=True)
    deadline=time.monotonic()+600
    while not (a.output/'CONTINUE').exists():
     if stopfile.exists():raise RuntimeError('operator stop requested')
     if time.monotonic()>deadline:raise TimeoutError('image review gate timed out')
     _assert_still(r,baseline);_check_safety(r);time.sleep(.2)
    print('IMAGE_REVIEW_CONTINUE',flush=True)
  completed=True
 except BaseException as e:
  error=type(e).__name__+': '+str(e);raise
 finally:
  if c is not None:
   for name,fn in [('stopJ',lambda:c.stopJ(.5)),('stopScript',c.stopScript)]:
    try:fn()
    except Exception as e:cleanup.append(name+': '+str(e))
  done.set()
  if thread:thread.join(timeout=2)
  try:dump(a.output/'final_robot_state.json',_state(r))
  except Exception as e:cleanup.append('final state: '+str(e))
  for w in writers:
   try:w.close({'capture_complete':completed})
   except Exception as e:cleanup.append('writer: '+str(e))
  for cam in cameras:
   try:cam.stop()
   except Exception as e:cleanup.append('camera: '+str(e))
  r.disconnect();dump(a.output/'trajectory.json',{'format':'ur5e_actual_trajectory_v1','samples':actual});dump(a.output/'run_status.json',{'completed':completed,'frames_per_camera':count,'error':error,'cleanup_errors':cleanup,'geometry_status':plan['geometry_status']})
  dump(a.output/'progress.json',{'state':'complete' if completed else 'stopped','saved_frames_per_camera':count,'planned_frames_per_camera':len(views)+1,'error':error,'updated_host_ns':time.time_ns()})
  uploader.sync([p for p in a.output.rglob('*') if p.is_file() and p.name!='STOP'])
 if completed:
  remote_report=uploader.verify(count);verify=remote_report['camera_verification'];alignment=remote_report['alignment']
  dump(scan/'summary.json',{'frames':count,'phase':'objects','motion':'real','T_tcp_wrist_camera':hand.tolist(),'T_base_fixed_camera':None,'fixed_extrinsics_status':'not_revalidated','camera_verification':verify,'alignment':alignment,'full_surface_coverage':False})
  if not all(x['ok'] for x in verify):raise RuntimeError('saved image verification failed')
  uploader.sync([scan/'summary.json'])
  import shutil
  shutil.rmtree(a.output)
  print('REAL SCAN COMPLETE',count,'RGBD pairs per camera',flush=True)
if __name__=='__main__':
 def terminate(signum,frame):raise KeyboardInterrupt('termination signal')
 signal.signal(signal.SIGTERM,terminate);main()
