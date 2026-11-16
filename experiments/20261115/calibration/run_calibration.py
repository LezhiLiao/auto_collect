"""Bounded wrist-only calibration. Default validates proposal, never moves.
Execution requires a current, explicit measured-clearance record tied to proposal SHA256.
"""
import argparse,hashlib,json,time
from pathlib import Path
import cv2,numpy as np,pyrealsense2 as rs
from scipy.spatial.transform import Rotation as R
ROOT=Path(__file__).resolve().parent

def dump(path,data):path.write_text(json.dumps(data,indent=2))
def state(r):return {'t_host_ns':time.time_ns(),'q_rad':r.getActualQ(),'tcp_base_m_rad':r.getActualTCPPose(),'qd_rad_s':r.getActualQd(),'safety_mode':r.getSafetyMode()}
def matrix(p):
 t=np.eye(4);t[:3,:3]=R.from_rotvec(p[3:]).as_matrix();t[:3,3]=p[:3];return t

def validate(plan):
 q0=np.array(plan['center_state']['q_rad']);prev=q0
 for v in plan['views']:
  q=np.array(v['q_rad']);d=q-q0
  if not np.all(np.isfinite(q)) or len(q)!=6:raise ValueError('invalid joints')
  if np.any(np.abs(d[:3])>1e-9) or np.count_nonzero(np.abs(d)>1e-9)>1 or np.max(np.abs(d))>np.deg2rad(6)+1e-9:raise ValueError('not a bounded wrist-only proposal')
  if np.count_nonzero(np.abs(q-prev)>1e-9)>1:raise ValueError('must return to center before changing joint')
  prev=q
 if np.max(np.abs(prev-q0))>1e-9:raise ValueError('must finish at center')
 if any(not v['predicted_board_in_image_with_50px_margin'] for v in plan['views'] if v['kind']=='sample'):raise ValueError('predicted visibility failed')
 return q0

def move(r,c,target,q0):
 start=state(r);qa=np.array(start['q_rad']);target=np.array(target)
 if start['safety_mode']!=1 or max(abs(x) for x in start['qd_rad_s'])>.005:raise RuntimeError('robot not stationary/normal')
 if np.max(np.abs(target-qa))<.0005:return
 if not c.moveJ(target.tolist(),.03,.08,True):raise RuntimeError('move rejected')
 deadline=time.monotonic()+20;settled=None
 while time.monotonic()<deadline:
  s=state(r);q=np.array(s['q_rad']);running=c.getAsyncOperationProgressEx().isAsyncOperationRunning()
  if s['safety_mode']!=1:raise RuntimeError('safety mode changed')
  if np.max(np.abs(q[:3]-q0[:3]))>.0005:raise RuntimeError('stationary arm joints moved')
  if np.any(q<np.minimum(qa,target)-.002) or np.any(q>np.maximum(qa,target)+.002):raise RuntimeError('left commanded joint segment')
  if max(abs(x) for x in s['qd_rad_s'])>.06:raise RuntimeError('joint speed exceeded limit')
  ok=not running and np.max(np.abs(q-target))<.002 and max(abs(x) for x in s['qd_rad_s'])<.003
  if ok:
   settled=settled or time.monotonic()
   if time.monotonic()-settled>.5:return
  else:settled=None
  time.sleep(.02)
 raise TimeoutError('motion did not settle')

def capture(pipe,r,out,index):
 before=state(r)
 if before['safety_mode']!=1:raise RuntimeError('unsafe state')
 # Discard buffered images and warm up at the stationary pose.
 for _ in range(10):
  frames=pipe.wait_for_frames(3000);s=state(r)
  if max(abs(x) for x in s['qd_rad_s'])>.003 or np.max(np.abs(np.subtract(s['q_rad'],before['q_rad'])))>.001:raise RuntimeError('motion during stationary capture')
 f=frames.get_color_frame();im=np.asanyarray(f.get_data()).copy();after=state(r)
 if after['safety_mode']!=1 or max(abs(x) for x in after['qd_rad_s'])>.003 or np.max(np.abs(np.subtract(after['q_rad'],before['q_rad'])))>.001:raise RuntimeError('unstable capture end')
 intr=f.profile.as_video_stream_profile().get_intrinsics();gray=cv2.cvtColor(im,cv2.COLOR_RGB2GRAY)
 ok,corners=cv2.findChessboardCornersSB(gray,(11,8),flags=cv2.CALIB_CB_EXHAUSTIVE|cv2.CALIB_CB_ACCURACY|cv2.CALIB_CB_NORMALIZE_IMAGE)
 if not ok:raise RuntimeError('11x8 board not detected; no further movement')
 rays=np.array([rs.rs2_deproject_pixel_to_point(intr,p.tolist(),1.) for p in corners.reshape(-1,2)])
 norm=rays[:,:2]/rays[:,2:];obj=np.zeros((88,3));obj[:,:2]=np.mgrid[0:11,0:8].T.reshape(-1,2)*.010
 ok,rv,tv=cv2.solvePnP(obj,norm,np.eye(3),None)
 if not ok:raise RuntimeError('PnP failed')
 proj=cv2.projectPoints(obj,rv,tv,np.eye(3),None)[0].reshape(-1,2)
 rms=float(np.sqrt(np.mean(np.sum(((proj-norm)*[intr.fx,intr.fy])**2,axis=1))))
 if rms>1.:raise RuntimeError(f'board fit RMS {rms:.3f} exceeds 1 px')
 t=np.eye(4);t[:3,:3]=cv2.Rodrigues(rv)[0];t[:3,3]=tv.ravel()
 name=f'{index:03d}.png';cv2.imwrite(str(out/name),cv2.cvtColor(im,cv2.COLOR_RGB2BGR))
 record={'image':name,'T_base_control':matrix(after['tcp_base_m_rad']).tolist(),'T_camera_board':t.tolist(),'before':before,'after':after,'corners_px':corners.reshape(-1,2).tolist(),'fit_rms_equivalent_px':rms,'sensor_timestamp_ms':f.get_timestamp(),'timestamp_domain':str(f.get_frame_timestamp_domain()),'actual_exposure_us':f.get_frame_metadata(rs.frame_metadata_value.actual_exposure) if f.supports_frame_metadata(rs.frame_metadata_value.actual_exposure) else None,'intrinsics':{'width':intr.width,'height':intr.height,'fx':intr.fx,'fy':intr.fy,'ppx':intr.ppx,'ppy':intr.ppy,'model':str(intr.model),'coeffs':intr.coeffs},'capture_contract':'stationary calibration sample, not certified reconstruction exposure-window capture'}
 dump(out/f'{index:03d}.json',record);return record

def main():
 p=argparse.ArgumentParser();p.add_argument('--execute',action='store_true');p.add_argument('--plan',type=Path,default=ROOT/'calibration_motion_proposal.json');p.add_argument('--clearance-record',type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
 planfile=a.plan;plan=json.loads(planfile.read_text());q0=validate(plan)
 digest=hashlib.sha256(planfile.read_bytes()).hexdigest();print('validated bounded proposal',digest,flush=True)
 if not a.execute:return
 if a.clearance_record is None or a.output is None:raise ValueError('clearance evidence and new output required')
 evidence=json.loads(a.clearance_record.read_text())
 if evidence.get('proposal_sha256')!=digest or evidence.get('operator_verified') is not True:raise ValueError('no matching measured clearance evidence')
 if evidence.get('max_moving_point_radius_m',99)>.5 or evidence.get('min_clearance_m',0)<.06:raise ValueError('clearance insufficient for bounded swept motion')
 a.output.mkdir(parents=True,exist_ok=False);dump(a.output/'proposal.json',plan);dump(a.output/'clearance_record.json',evidence)
 import rtde_receive,rtde_control
 r=rtde_receive.RTDEReceiveInterface('192.168.10.110');c=None;pipe=None;records=[];success=False
 try:
  s=state(r)
  if s['safety_mode']!=1 or np.max(np.abs(np.subtract(s['q_rad'],q0)))>.0005 or max(abs(x) for x in s['qd_rad_s'])>.003:raise RuntimeError('starting pose/state differs; replan')
  pipe=rs.pipeline();cfg=rs.config();cfg.enable_device('260322276316');cfg.enable_stream(rs.stream.color,1280,720,rs.format.rgb8,15);pipe.start(cfg)
  # Validate board before creating a control interface.
  records.append(capture(pipe,r,a.output,0))
  c=rtde_control.RTDEControlInterface('192.168.10.110')
  for v in plan['views'][1:]:
   move(r,c,v['q_rad'],q0)
   if v['kind']=='sample':
    rec=capture(pipe,r,a.output,len(records));rec['proposal_view_id']=v['id'];records.append(rec);dump(a.output/'samples.json',{'samples':records})
    print('calibration sample',len(records)-1,'of 12',flush=True)
  success=True
 finally:
  cleanup_errors=[]
  if c is not None:
   for name,fn in [('stopJ',lambda:c.stopJ(.5)),('stopScript',c.stopScript)]:
    try:fn()
    except Exception as exc:cleanup_errors.append(name+': '+str(exc))
  if pipe is not None:
   try:pipe.stop()
   except Exception as exc:cleanup_errors.append('camera stop: '+str(exc))
  try:r.disconnect()
  except Exception as exc:cleanup_errors.append('disconnect: '+str(exc))
  dump(a.output/'samples.json',{'samples':records});dump(a.output/'status.json',{'acquisition_complete':success,'sample_count':len(records),'returned_to_center':success,'fresh_handeye_solved':False,'cleanup_errors':cleanup_errors})
if __name__=='__main__':main()
