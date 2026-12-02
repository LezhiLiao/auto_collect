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
  assert asynchronous and speed<=.02 and acceleration<=.04 and not self.running
  listener=socket.socket();listener.bind(('192.168.10.100',0));listener.listen(1);listener.settimeout(5);port=listener.getsockname()[1];self.running=True;self.motion_error=None
  script='def autocollect_bounded_registration():\n  if socket_open("192.168.10.100", '+str(port)+', "ac_move"):\n    socket_send_line("START", "ac_move")\n    if is_within_safety_limits('+json.dumps(q)+'):\n      movej('+json.dumps(q)+', a='+str(acceleration)+', v='+str(speed)+', r=0)\n      socket_send_line("DONE", "ac_move")\n    else:\n      socket_send_line("REJECTED", "ac_move")\n    end\n    socket_close("ac_move")\n  end\nend\n'
  def wait_done():
   try:
    conn,_=listener.accept();conn.settimeout(20)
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

control=None;pipes={};blobs={};armed=None;motion_count=0
def state():
 t0=time.time_ns()
 out={'q_rad':receiver.getActualQ(),'qd_rad_s':receiver.getActualQd(),'tcp_base_m_rad':receiver.getActualTCPPose(),'tcp_speed_m_rad_s':receiver.getActualTCPSpeed(),'safety_mode':receiver.getSafetyMode(),'robot_mode':receiver.getRobotMode(),'robot_time_s':receiver.getTimestamp()}
 out['host_read_start_ns']=t0;out['host_read_end_ns']=time.time_ns();return out
def still(s,anchor=None):
 assert s['safety_mode']==1,'robot not NORMAL'
 assert max(abs(v) for v in s['qd_rad_s'])<.003,'robot not stationary'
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
 assert not blobs,'release previous RAM capture after server verification first'
 start_cameras();anchor=state();still(anchor);records={};files=[]
 for role,(pipe,profile) in pipes.items():
  before=state();still(before,anchor['q_rad']);start_ns=time.time_ns()
  for _ in range(6):frames=pipe.wait_for_frames(4000);still(state(),anchor['q_rad'])
  color=frames.get_color_frame();depth=frames.get_depth_frame();assert color and depth
  after=state();still(after,anchor['q_rad'])
  cprof=color.profile.as_video_stream_profile();dprof=depth.profile.as_video_stream_profile()
  ext=dprof.get_extrinsics_to(cprof)
  rec={'state_before':before,'state_after':after,'host_drain_start_ns':start_ns,'host_arrival_ns':time.time_ns(),'color':frame_meta(color),'depth':frame_meta(depth),'color_intrinsics':intrinsics(cprof.get_intrinsics()),'depth_intrinsics':intrinsics(dprof.get_intrinsics()),'depth_units_m':profile.get_device().first_depth_sensor().get_depth_scale(),'depth_to_color':{'rotation_column_major':list(ext.rotation),'translation_m':list(ext.translation)},'align_depth_to_color':False,'device':{k:profile.get_device().get_info(getattr(rs.camera_info,k)) for k in ['name','serial_number','firmware_version']},'board':board_observation(color)}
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
class Handler(BaseHTTPRequestHandler):
 def log_message(self,*args):pass
 def do_POST(self):
  try:
   n=int(self.headers['Content-Length']);assert n<4*1024**2;payload=json.loads(self.rfile.read(n));out=dispatch(payload);status=200
  except Exception as e:out={'error':type(e).__name__+': '+str(e),'traceback':traceback.format_exc()};status=500
  raw=json.dumps(out).encode();self.send_response(status);self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(raw)));self.end_headers();self.wfile.write(raw)
server=HTTPServer(('127.0.0.1',0),Handler)
print(json.dumps({'bridge_port':server.server_port,'read_only_until_checked_registration_armed':True,'persistent_local_writes':False}),flush=True)
server.serve_forever()
