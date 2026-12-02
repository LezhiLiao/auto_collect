"""Client RAM-only device endpoint. Source/evidence remain on server; no SSH creation."""
import base64,hashlib,json,socket,time,traceback,threading,sys,faulthandler,signal
faulthandler.register(signal.SIGUSR1)
from http.server import BaseHTTPRequestHandler,HTTPServer
import cv2,numpy as np,pyrealsense2 as rs,rtde_receive,rtde_control
cv2.setNumThreads(2)
HOST='192.168.10.110'; receiver=rtde_receive.RTDEReceiveInterface(HOST,50.0)

class URScriptControl:
 def __init__(self):self.running=False;self.motion_error=None
 def _send(self,script):
  with socket.create_connection((HOST,30002),timeout=2) as s:s.sendall(script.encode())
 def query(self,expressions):
  with socket.socket() as listener:
   listener.bind(('192.168.10.100',0));listener.listen(1);listener.settimeout(5);port=listener.getsockname()[1]
   lines=['def autocollect_query():','  if socket_open("192.168.10.100", '+str(port)+', "ac_query"):']
   for expr in expressions:lines.append('    socket_send_line(to_str('+expr+'), "ac_query")')
   lines+=['    socket_close("ac_query")','  end','end']
   self._send('\n'.join(lines)+'\n');conn,_=listener.accept();conn.settimeout(3)
   with conn:
    raw=b''
    while True:
     b=conn.recv(8192)
     if not b:break
     raw+=b
   values=[]
   for line in raw.decode().splitlines():
    line=line.strip()
    if line in ['True','False']:values.append(line=='True')
    else:
     if line.startswith('p['):line=line[1:]
     values.append(json.loads(line))
   assert len(values)==len(expressions)
   return values
 def getForwardKinematics(self,q,tcp):
  return self.query(['get_forward_kin('+json.dumps(q)+', p'+json.dumps(tcp)+')'])[0]
 def getTCPOffset(self):return self.query(['get_tcp_offset()'])[0]
 def isJointsWithinSafetyLimits(self,q):return self.query(['is_within_safety_limits('+json.dumps(q)+')'])[0]
 def moveJ(self,q,speed,acceleration,asynchronous):
  assert asynchronous and speed<=0.666667 and acceleration<=0.933334 and not self.running
  listener=socket.socket();listener.bind(('192.168.10.100',0));listener.listen(1);listener.settimeout(5);port=listener.getsockname()[1];self.running=True;self.motion_error=None
  script='def autocollect_bounded_registration():\n  if socket_open("192.168.10.100", '+str(port)+', "ac_move"):\n    socket_send_line("START", "ac_move")\n    if is_within_safety_limits('+json.dumps(q)+'):\n      movej('+json.dumps(q)+', a='+str(acceleration)+', v='+str(speed)+', r=0)\n      socket_send_line("DONE", "ac_move")\n    else:\n      socket_send_line("REJECTED", "ac_move")\n    end\n    socket_close("ac_move")\n  end\nend\n'
  def wait_done():
   try:
    conn,_=listener.accept();conn.settimeout(90)
    with conn:
     raw=b''
     while True:
      b=conn.recv(4096)
      if not b:break
      raw+=b
    assert b'DONE' in raw,raw
   except Exception as e:self.motion_error=str(e)
   finally:listener.close();self.running=False
  threading.Thread(target=wait_done,daemon=True).start()
  try:self._send(script)
  except Exception:self.running=False;listener.close();raise
  return True
 def getAsyncOperationProgressEx(self):return self
 def isAsyncOperationRunning(self):
  if self.motion_error:raise RuntimeError(self.motion_error)
  return self.running
 def stopJ(self,a):
  self._send('def autocollect_stop():\n  stopj('+str(a)+')\nend\n')
 def stopScript(self):
  if self.running:self.stopJ(.5)
 def disconnect(self):pass
def primary_kinematics():
 import struct
 with socket.create_connection((HOST,30011),timeout=2) as s:
  s.settimeout(3)
  def read(n):
   b=b''
   while len(b)<n:
    data=s.recv(n-len(b));assert data,'Primary stream EOF';b+=data
   return b
  out={}
  for _ in range(30):
   length,typ=struct.unpack('!IB',read(5));body=read(length-5)
   if typ!=16:continue
   pos=0
   while pos+5<=len(body):
    size,kind=struct.unpack_from('!IB',body,pos);payload=body[pos+5:pos+size]
    if kind==4 and len(payload)>=96:out['cartesian_info']={'tcp':list(struct.unpack_from('!6d',payload,0)),'tcp_offset':list(struct.unpack_from('!6d',payload,48))}
    if kind==5 and len(payload)>=220:out['kinematics_info']={'checksum':list(struct.unpack_from('!6I',payload,0)),'DHtheta':list(struct.unpack_from('!6d',payload,24)),'DHa':list(struct.unpack_from('!6d',payload,72)),'DHd':list(struct.unpack_from('!6d',payload,120)),'DHalpha':list(struct.unpack_from('!6d',payload,168)),'calibration_status':struct.unpack_from('!I',payload,216)[0]}
    if kind==6 and len(payload)>=96:out['joint_limits_rad']=np.array(struct.unpack_from('!12d',payload,0)).reshape(6,2).tolist()
    pos+=size
   if 'kinematics_info' in out and 'cartesian_info' in out:break
 return out

control=None;pipes={};blobs={};armed=None;motion_count=12
last_device_error=None;capture_context={}
def state():
 t0=time.time_ns()
 out={'q_rad':receiver.getActualQ(),'qd_rad_s':receiver.getActualQd(),'tcp_base_m_rad':receiver.getActualTCPPose(),'tcp_speed_m_rad_s':receiver.getActualTCPSpeed(),'safety_mode':receiver.getSafetyMode(),'robot_mode':receiver.getRobotMode(),'robot_time_s':receiver.getTimestamp()}
 out['rtde_connected']=bool(receiver.isConnected())
 out['host_read_start_ns']=t0;out['host_read_end_ns']=time.time_ns();return out
def still(s,anchor=None):
 assert s['safety_mode']==1,'robot not NORMAL'
 assert max(abs(v) for v in s['qd_rad_s'])<.003,'robot not stationary: '+json.dumps(s)
 if anchor is not None:assert np.max(np.abs(np.array(s['q_rad'])-anchor))<.001,'robot pose changed'
def dashboard():
 with socket.create_connection((HOST,29999),timeout=2) as s:
  s.settimeout(2);s.recv(4096);out={}
  for cmd in ['is in remote control','safetystatus','running']:
   s.sendall((cmd+'\n').encode());out[cmd]=s.recv(4096).decode().strip()
  return out
def controller():
 global control
 if control is None:
  still(state());d=dashboard();assert d['is in remote control']=='true',d;assert d['running']=='Program running: false',d
  control=URScriptControl()
 return control
def intrinsics(x):
 return {'width':x.width,'height':x.height,'fx':x.fx,'fy':x.fy,'ppx':x.ppx,'ppy':x.ppy,'model':str(x.model),'coeffs':list(x.coeffs)}
def start_cameras():
 if pipes:return
 found={d.get_info(rs.camera_info.serial_number):d for d in rs.context().query_devices()}
 for role,serial in [('wrist','260322276316'),('fixed','405622076435')]:
  assert serial in found
  cfg=rs.config();cfg.enable_device(serial)
  cfg.enable_stream(rs.stream.color,1280,720,rs.format.bgr8,15)
  cfg.enable_stream(rs.stream.depth,1280,720,rs.format.z16,15)
  pipe=rs.pipeline();profile=pipe.start(cfg);pipes[role]=(pipe,profile)
 for role,(pipe,profile) in pipes.items():
  for _ in range(20):pipe.wait_for_frames(4000)
def frame_meta(frame):
 out={'frame_number':frame.get_frame_number(),'timestamp_ms':frame.get_timestamp(),'timestamp_domain':str(frame.get_frame_timestamp_domain())}
 for n in ['actual_exposure','gain_level','sensor_timestamp','frame_timestamp','time_of_arrival','white_balance']:
  key=getattr(rs.frame_metadata_value,n,None)
  if key is not None and frame.supports_frame_metadata(key):out[n]=frame.get_frame_metadata(key)
 return out
def board_observation(color):
 im=np.asanyarray(color.get_data());d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
 params=cv2.aruco.DetectorParameters();params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
 corners,ids,_=cv2.aruco.ArucoDetector(d,params).detectMarkers(im)
 if ids is None:return {'detected':False}
 board=cv2.aruco.CharucoBoard((14,9),.020,.015,d);obj=board.getObjPoints();sel=[i for i,x in enumerate(ids.ravel()) if x<len(obj)]
 if len(sel)<4:return {'detected':False,'markers':len(sel)}
 points=np.concatenate([obj[int(ids[i,0])] for i in sel]).astype(float);px=np.concatenate([corners[i].reshape(4,2) for i in sel]).astype(float)
 intr=color.profile.as_video_stream_profile().get_intrinsics()
 rays=np.array([rs.rs2_deproject_pixel_to_point(intr,p.tolist(),1.) for p in px]);norm=rays[:,:2]/rays[:,2:]
 ok,rv,tv,indices=cv2.solvePnPRansac(points,norm,np.eye(3),None,reprojectionError=2./max(intr.fx,intr.fy),iterationsCount=200)
 if not ok or indices is None:return {'detected':False,'reason':'PnP failure'}
 keep=indices.ravel();rv,tv=cv2.solvePnPRefineLM(points[keep],norm[keep],np.eye(3),None,rv,tv)
 projected=cv2.projectPoints(points,rv,tv,np.eye(3),None)[0].reshape(-1,2)
 residual=np.linalg.norm((projected-norm)*[intr.fx,intr.fy],axis=1)
 T=np.eye(4);T[:3,:3]=cv2.Rodrigues(rv)[0];T[:3,3]=tv.ravel()
 return {'detected':True,'markers':len(sel),'corner_count':len(points),'inlier_count':len(keep),'inlier_rms_equivalent_px':float(np.sqrt(np.mean(residual[keep]**2))),'T_camera_board_raw':T.tolist(),'raw_board_convention':'OpenCV ChArUco x across columns, y across rows; z=x cross y','ids':[int(ids[i,0]) for i in sel],'corners_px':px.tolist(),'board_points_m':points.tolist()}
def capture():
 global capture_context
 capture_context={'stage':'start','time_ns':time.time_ns()}
 assert not blobs,'release previous RAM capture after server verification first'
 start_cameras();capture_context['stage']='settle';anchor=wait_stable_pose(np.array(state()['q_rad']));records={};files=[]
 for role,(pipe,profile) in pipes.items():
  capture_context.update(stage='drain_frames',camera=role);before=state();still(before,anchor['q_rad']);start_ns=time.time_ns()
  for _ in range(4):frames=pipe.wait_for_frames(4000);still(state(),anchor['q_rad'])
  color=frames.get_color_frame();depth=frames.get_depth_frame();assert color and depth
  after=state();still(after,anchor['q_rad'])
  capture_context['stage']='metadata_and_board_detection'
  cprof=color.profile.as_video_stream_profile();dprof=depth.profile.as_video_stream_profile()
  ext=dprof.get_extrinsics_to(cprof)
  rec={'state_before':before,'state_after':after,'host_drain_start_ns':start_ns,'host_arrival_ns':time.time_ns(),'color':frame_meta(color),'depth':frame_meta(depth),'color_intrinsics':intrinsics(cprof.get_intrinsics()),'depth_intrinsics':intrinsics(dprof.get_intrinsics()),'depth_units_m':profile.get_device().first_depth_sensor().get_depth_scale(),'depth_to_color':{'rotation_column_major':list(ext.rotation),'translation_m':list(ext.translation)},'align_depth_to_color':False,'device':{k:profile.get_device().get_info(getattr(rs.camera_info,k)) for k in ['name','serial_number','firmware_version']},'board':board_observation(color),'locked_sensor_settings':locked_settings.get(role,[])}
  capture_context['stage']='encode_png'
  for stream,frame in [('color',color),('depth',depth)]:
   ok,encoded=cv2.imencode('.png',np.asanyarray(frame.get_data()),[cv2.IMWRITE_PNG_COMPRESSION,3]);assert ok
   name=role+'_'+stream+'.png';raw=encoded.tobytes();blobs[name]=raw;files.append({'name':name,'bytes':len(raw),'sha256':hashlib.sha256(raw).hexdigest()})
  records[role]=rec
 raw=(json.dumps({'cameras':records,'capture_stationary':True,'hardware_motion_commands_sent':motion_count},indent=2)+'\n').encode();blobs['sample.json']=raw;files.append({'name':'sample.json','bytes':len(raw),'sha256':hashlib.sha256(raw).hexdigest()})
 assert sum(len(x) for x in blobs.values())<64*1024**2
 return {'files':files,'cameras':records}
def dispatch(c):
 global armed,motion_count
 cmd=c['command']
 if cmd=='kinematics':return primary_kinematics()
 if cmd=='fk_batch':
  ctrl=controller();qs=c['qs'];assert len(qs)<=30 and np.asarray(qs).shape[1]==6
  poses=ctrl.query(['get_forward_kin('+json.dumps(q)+', p[0,0,0,0,0,0])' for q in qs]);return {'qs':qs,'flange_poses':poses,'tcp_offset':ctrl.getTCPOffset(),'state':state()}
 if cmd=='state':return {'state':state(),'dashboard':dashboard(),'motion_count':motion_count}
 if cmd=='capture':return capture()
 if cmd=='read':
  raw=blobs[c['name']];a=int(c['offset']);n=min(int(c['count']),196608);return {'data_base64':base64.b64encode(raw[a:a+n]).decode()}
 if cmd=='release':blobs.clear();return {'released':True}
 if cmd=='fk':
  ctrl=controller();q=c.get('q',state()['q_rad']);print('FK_BEGIN',flush=True);pose=ctrl.getForwardKinematics(q,[0.]*6);print('FK_DONE',flush=True);offset=ctrl.getTCPOffset();print('TCP_OFFSET_DONE',flush=True);safe=ctrl.isJointsWithinSafetyLimits(q);print('SAFETY_QUERY_DONE',flush=True);return {'q_rad':q,'flange_pose':pose,'tcp_offset':offset,'within_safety_limits':safe,'state':state()}
 if cmd=='arm_registration':
  assert c.get('path_checks_passed') is True and len(c['plan_sha256'])==64
  center=np.array(c['center_q_rad'],float);still(state(),center)
  goals=np.array(c['goals_q_rad'],float);assert goals.ndim==2 and goals.shape[1]==6 and np.isfinite(goals).all()
  assert np.max(abs(goals[:,:3]-center[:3]))<1e-8
  assert np.max(abs(goals-center))<=np.deg2rad(4)+1e-8
  prev=center
  for q in goals:
   assert np.count_nonzero(abs(q-center)>1e-7)<=1
   assert np.count_nonzero(abs(q-prev)>1e-7)<=1
   prev=q
  assert np.max(abs(goals[-1]-center))<1e-8
  ctrl=controller();assert all(ctrl.isJointsWithinSafetyLimits(q.tolist()) for q in goals)
  armed={'center':center,'goals':goals,'next':0,'sha':c['plan_sha256']};return {'armed':True,'goal_count':len(goals)}
 if cmd=='move_registration':
  assert armed and c['plan_sha256']==armed['sha'];i=armed['next'];q=armed['goals'][i];center=armed['center'];prev=center if i==0 else armed['goals'][i-1]
  before=state();still(before,prev);qa=np.array(before['q_rad']);ctrl=controller();motion_count+=1;history=[];success=False
  try:
   assert ctrl.moveJ(q.tolist(),.02,.04,True),'move rejected'
   deadline=time.monotonic()+20;stable=None
   while time.monotonic()<deadline:
    s=state();history.append(s);actual=np.array(s['q_rad'])
    assert s['safety_mode']==1
    assert np.max(abs(actual[:3]-center[:3]))<.001
    assert np.all(actual>=np.minimum(qa,q)-.002) and np.all(actual<=np.maximum(qa,q)+.002)
    assert max(abs(v) for v in s['qd_rad_s'])<.04
    assert np.linalg.norm(np.array(s['tcp_base_m_rad'][:3])-before['tcp_base_m_rad'][:3])<.035
    ok=not ctrl.getAsyncOperationProgressEx().isAsyncOperationRunning() and np.max(abs(actual-q))<.001 and max(abs(v) for v in s['qd_rad_s'])<.003
    stable=(stable or time.monotonic()) if ok else None
    if stable and time.monotonic()-stable>.6:success=True;break
    time.sleep(.02)
   assert success,'motion did not settle'
  finally:
   if not success:ctrl.stopJ(.5);armed=None
  armed['next']+=1
  return {'completed_goal':i,'state_after':state(),'trajectory':history,'motion_count':motion_count}
 if cmd=='close':
  if control is not None:control.stopScript();control.disconnect()
  for pipe,_ in pipes.values():pipe.stop()
  receiver.disconnect();threading.Thread(target=server.shutdown,daemon=True).start();return {'closed':True}
 raise ValueError('unknown command')

# Full scan mode: one frozen plan, bounded RAM images, no geometry/IK work per frame.
scan=None; active_request_socket=None; locked_settings={}; last_motion_failure=None
RUNTIME_POLICY={'version': 'bounded_40mm_nativeccd_v4', 'speed_rad_s': 0.6666666666666666, 'acceleration_rad_s2': 0.9333333333333332, 'first_move_speed_rad_s': 0.3333333333333333, 'wrist3_reference_rad': -0.36762887636293584, 'max_wrist3_offset_deg': 150, 'reference_note': 'joint angle at collection start; this is a software excursion budget, not a measured cable tension limit', 'max_command_joint_delta_deg': 25, 'max_command_wrist3_delta_deg': 20, 'minimum_scaled_jacobian_singular_value': 0.03, 'jacobian_characteristic_length_m': 0.4, 'elbow_range_deg': [10, 170], 'wrist2_range_deg': [-170, -10], 'path_joint_step_rad': 0.005, 'end_parking': 'return to original joint angles with no added turns; must be connected and checked', 'user_approved_resume_after_fix': True, 'minimum_nonadjacent_self_clearance_m': 0.04, 'near_joint_clearance_m': {'base_link | upper_arm_link': 0.012, 'wrist_1_link | wrist_3_link': 0.015, 'forearm_link | wrist_2_link': 0.03}, 'self_clearance_note': '40 mm for independent moving arm/tool/environment pairs. Near-joint housing clearances are explicitly checked at their fixed assembly thresholds, not silently excluded. Original adjacent and same-weld assembly exclusions retained.', 'minimum_environment_clearance_m': 0.04, 'collision_engine': 'MuJoCo 3.2.5 native GJK; ccd_iterations=200; ccd_tolerance=1e-8'}
RUNTIME_POLICY_SHA='583a8b44349e0e5b95232876b08bda4dbfde1a6a2fa5258f945c6c3220cd30f0'
def socket_is_alive():
 import select
 s=active_request_socket
 if s is None:return True
 ready,_,_=select.select([s],[],[],0)
 return not ready or bool(s.recv(1,socket.MSG_PEEK))
def scan_prepare():
 start_cameras()
 for role,(pipe,profile) in pipes.items():
  rows=[]
  for sensor in profile.get_device().query_sensors():
   row={'sensor':sensor.get_info(rs.camera_info.name)}
   for auto,val in [('enable_auto_exposure','exposure'),('enable_auto_white_balance','white_balance')]:
    opt=getattr(rs.option,auto);valueopt=getattr(rs.option,val)
    if sensor.supports(opt) and sensor.supports(valueopt):
     value=sensor.get_option(valueopt)
     if sensor.get_option(opt):sensor.set_option(opt,0);sensor.set_option(valueopt,value)
   for name in ['enable_auto_exposure','enable_auto_white_balance','exposure','gain','white_balance']:
    opt=getattr(rs.option,name)
    if sensor.supports(opt):row[name]=sensor.get_option(opt)
   rows.append(row)
  locked_settings[role]=rows
 return {'cameras':list(pipes),'locked_sensor_settings':locked_settings,'state':state()}
def wait_stable_pose(anchor,timeout=3.0):
 global last_motion_failure
 start=time.monotonic();stable=None;first_robot_time=None;max_velocity=0.;samples=0
 while time.monotonic()-start<timeout:
  current=state();samples+=1;velocity=max(abs(v) for v in current['qd_rad_s']);max_velocity=max(max_velocity,velocity)
  assert current['safety_mode']==1 and current['robot_mode']==7,'Robot mode/safety changed while waiting to settle'
  assert socket_is_alive(),'Server transport lost during settle wait'
  ok=velocity<.003 and np.max(abs(np.array(current['q_rad'])-anchor))<.001
  if ok and stable is None:stable=time.monotonic();first_robot_time=current['robot_time_s']
  if not ok:stable=None;first_robot_time=None
  if stable is not None and time.monotonic()-stable>=.2 and current['robot_time_s']-first_robot_time>=.16:return current
  time.sleep(.02)
 last_motion_failure={'stage':'pre_move_settle_wait','max_observed_joint_speed_rad_s':max_velocity,'samples':samples,'state':current,'anchor_q_rad':np.asarray(anchor).tolist(),'motion_command_sent':False}
 raise RuntimeError('No continuous stationary interval before next move: '+json.dumps(last_motion_failure))

old_dispatch=dispatch
def dispatch(c):
 global scan,motion_count,last_motion_failure
 cmd=c['command']
 if cmd=='prepare_scan':return scan_prepare()
 if cmd=='arm_scan':
  assert c['approval']['approved'] is True and c['controller_check_passed'] is True
  p=c['plan'];qs=np.asarray([w['q_rad'] for w in p['execution_waypoints']],float)
  assert qs.shape[1]==6 and len(qs)<=3000 and np.isfinite(qs).all()
  assert c['execution_sha256']==hashlib.sha256(c['execution_json'].encode()).hexdigest()
  assert json.loads(c['execution_json'])==p
  resume=c.get('resume_completed_waypoint')
  expected=p['measured_resume_start_q_rad'] if resume is None else p['execution_waypoints'][resume]['q_rad']
  s=state();still(s,expected);assert s['robot_mode']==7
  motion_count=max(motion_count,c.get('motion_count_base',motion_count))
  d=dashboard();assert d['running']=='Program running: false' and d['is in remote control']=='true',d
  assert .0<p['timing']['speed_rad_s']<=0.666667 and .0<p['timing']['acceleration_rad_s2']<=0.933334
  assert p['motion_policy']==RUNTIME_POLICY and p['motion_policy_sha256']==RUNTIME_POLICY_SHA
  assert np.max(abs(qs[:,5]-RUNTIME_POLICY['wrist3_reference_rad']))<=np.radians(150)+1e-8
  assert np.all((qs[:,2]>=np.radians(10))&(qs[:,2]<=np.radians(170)))
  assert np.all((qs[:,4]>=np.radians(-170))&(qs[:,4]<=np.radians(-10)))
  steps=np.diff(np.vstack([p['measured_resume_start_q_rad'],qs]),axis=0)
  assert np.max(abs(steps))<=np.radians(25)+1e-8 and np.max(abs(steps[:,5]))<=np.radians(20)+1e-8
  scan={'plan':p,'sha':c['execution_sha256'],'next':0 if resume is None else resume+1,'last_capture_released':True,'motion_count_at_start':motion_count}
  controller()
  return {'armed':True,'waypoints':len(qs),'state':s}
 if cmd=='last_motion_failure':return last_motion_failure
 if cmd=='scan_progress':return {'next_waypoint':scan['next'] if scan else None,'state':state(),'motion_count':motion_count}
 if cmd=='move_scan':
  assert scan and c['execution_sha256']==scan['sha'] and not blobs
  i=scan['next'];assert c['waypoint_index']==i
  p=scan['plan'];w=p['execution_waypoints'][i];q=np.array(w['q_rad'])
  prev=np.array(p['measured_resume_start_q_rad'] if i==0 else p['execution_waypoints'][i-1]['q_rad'])
  before=wait_stable_pose(prev)
  qa=np.array(before['q_rad']);delta=q-qa
  assert np.max(abs(delta))<=np.radians(25)+.002 and abs(delta[5])<=np.radians(20)+.002
  v=p['timing']['first_move_speed_rad_s'] if i==0 else p['timing']['speed_rad_s'];acc=p['timing']['acceleration_rad_s2']
  ctrl=controller();history=[];success=False;stable=None;stationary_ns=None;t0=time.monotonic();robot_time=None;fresh_at=t0
  try:
   motion_count+=1;assert ctrl.moveJ(q.tolist(),v,acc,True)
   distance=float(np.max(abs(delta)));nominal=2*np.sqrt(distance/acc) if distance<v*v/acc else distance/v+v/acc
   deadline=t0+max(15.,nominal*4+8)
   while time.monotonic()<deadline:
    s=state();history.append(s);actual=np.array(s['q_rad'])
    if s['robot_time_s']!=robot_time:robot_time=s['robot_time_s'];fresh_at=time.monotonic()
    assert time.monotonic()-fresh_at<.4,'RTDE telemetry stale'
    assert s['safety_mode']==1 and s['robot_mode']==7,'Robot mode/safety changed'
    assert socket_is_alive(),'Server transport lost; stopping finite motion'
    frac=float(np.clip(np.dot(actual-qa,delta)/max(float(delta@delta),1e-12),0,1))
    assert np.max(abs(actual-(qa+frac*delta)))<.004,'Joint path tracking deviation'
    assert abs(actual[5]-RUNTIME_POLICY['wrist3_reference_rad'])<np.radians(150)+.002,'Wrist cable excursion bound'
    assert max(abs(x) for x in s['qd_rad_s'])<.76,'Joint speed outside commanded bound'
    done=not ctrl.getAsyncOperationProgressEx().isAsyncOperationRunning()
    settled=done and np.max(abs(actual-q))<.001 and max(abs(x) for x in s['qd_rad_s'])<.003
    if settled and stable is None:stable=time.monotonic();stationary_ns=time.time_ns()
    if not settled:stable=None;stationary_ns=None
    dwell=.2
    if stable is not None and time.monotonic()-stable>=dwell:success=True;break
    time.sleep(.02)
   assert success,'Motion did not settle before deadline'
  finally:
   if not success:
    last_motion_failure={'waypoint_index':i,'target_q_rad':q.tolist(),'state':state(),'trajectory':history,'exception':traceback.format_exc()}
    try:ctrl.stopJ(2.0)
    finally:scan=None
  scan['next']+=1
  return {'waypoint_index':i,'capture_index':w['capture_index'],'state_before':before,'state_after':state(),'stationary_since_host_ns':stationary_ns,'trajectory':history,'elapsed_s':time.monotonic()-t0,'speed_rad_s':v,'acceleration_rad_s2':acc,'motion_count':motion_count}
 if cmd=='disarm_scan':
  assert not (control and control.running);scan=None;return {'disarmed':True,'state':state()}
 return old_dispatch(c)

class Handler(BaseHTTPRequestHandler):
 def log_message(self,*args):pass
 def do_GET(self):
  from urllib.parse import unquote
  name=unquote(self.path.removeprefix('/blob/'))
  if not self.path.startswith('/blob/') or name not in blobs:self.send_error(404);return
  raw=blobs[name];self.send_response(200);self.send_header('Content-Type','application/octet-stream');self.send_header('Content-Length',str(len(raw)));self.end_headers();self.wfile.write(raw)
 def do_POST(self):
  global active_request_socket,last_device_error
  active_request_socket=self.connection
  try:
   n=int(self.headers['Content-Length']);assert n<32*1024**2;payload=json.loads(self.rfile.read(n));out=dispatch(payload);status=200
  except Exception as e:
   out={'error':type(e).__name__+': '+str(e),'traceback':traceback.format_exc(),'command':locals().get('payload',{}).get('command'),'capture_context':dict(capture_context),'partial_blobs':list(blobs),'time_ns':time.time_ns()}
   try:out['state']=state()
   except Exception as telemetry_error:out['state_error']=repr(telemetry_error)
   last_device_error=out;status=500;print(json.dumps({'device_error':out}),flush=True)
  raw=json.dumps(out).encode();self.send_response(status);self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(raw)));self.end_headers();self.wfile.write(raw)
server=HTTPServer(('127.0.0.1',33261),Handler)
print(json.dumps({'bridge_port':server.server_port,'read_only_until_checked_plan_armed':True,'persistent_local_writes':False}),flush=True)
def bridge_heartbeat():
 while True:
  time.sleep(20)
  print(json.dumps({'heartbeat_ns':time.time_ns(),'motion_count':motion_count,'next_waypoint':scan['next'] if scan else None}),flush=True)
threading.Thread(target=bridge_heartbeat,daemon=True).start()
server.serve_forever()
