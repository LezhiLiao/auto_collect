from pathlib import Path
import json,cv2,numpy as np,pyrealsense2 as rs,subprocess
from scipy.spatial.transform import Rotation as R
root=Path('/home/heidashaui/Project/data_collection');anchor=json.loads((root/'auto_recons/261115_photo_scan_plan/photo_board_anchor.json').read_text());H=np.array(anchor['H_photo_from_board_xy']);photo=cv2.imread('/home/heidashaui/桌面/261115_recon_desktop.jpg');params=cv2.aruco.DetectorParameters();params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX;det=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000),params)
cs,ids,_=det.detectMarkers(cv2.resize(photo,None,fx=2,fy=2));template={int(i):cv2.perspectiveTransform(c.astype('float64')/2,np.linalg.inv(H)).reshape(4,2) for i,c in zip(ids.ravel(),cs)}
template={int(k):np.array(v) for k,v in json.loads(Path('/dev/shm/video_marker_geometry.json').read_text()).items()}
p=Path('/home/heidashaui/Project/sim2real_deploy/logs/place_cube_native_simple_1794735486812904745');rows=[json.loads(l) for l in (p/'samples.jsonl').read_text().splitlines()];meta=json.loads((p/'events.jsonl').read_text().splitlines()[0]);c=meta['cameras']['wrist']['intrinsics'];intr=rs.intrinsics()
for k in ['width','height','fx','fy','ppx','ppy','coeffs']:setattr(intr,k,c[k])
intr.model=rs.distortion.inverse_brown_conrady;hand=np.array(json.loads((root/'auto_recons/261115_fresh_calibration/actual_run_01/fresh_handeye_result.json').read_text())['T_tcp_wrist_camera']);out=[]
for idx in range(len(rows)):
 row=rows[idx];im=cv2.imread(str(p/row['images']['wrist']));cc,ii,_=det.detectMarkers(cv2.resize(im,None,fx=2,fy=2))
 if ii is None:continue
 selected=[(int(i),v.reshape(4,2)/2) for i,v in zip(ii.ravel(),cc) if int(i) in template]
 if len(selected)<4:continue
 points=np.concatenate([template[i] for i,v in selected]);obj=np.c_[points,np.zeros(len(points))];pix=np.concatenate([v for i,v in selected]);rays=np.array([rs.rs2_deproject_pixel_to_point(intr,v.tolist(),1.) for v in pix]);norm=rays[:,:2]/rays[:,2:];ok,rv,tv,inliers=cv2.solvePnPRansac(obj,norm,np.eye(3),None,reprojectionError=2/intr.fx,iterationsCount=150)
 if not ok:continue
 use=inliers.ravel();rv,tv=cv2.solvePnPRefineLM(obj[use],norm[use],np.eye(3),None,rv,tv);pr=cv2.projectPoints(obj[use],rv,tv,np.eye(3),None)[0].reshape(-1,2);err=np.linalg.norm((pr-norm[use])*[intr.fx,intr.fy],axis=1);T=np.eye(4);T[:3,:3]=R.from_rotvec(rv.ravel()).as_matrix();T[:3,3]=tv.ravel();tcp=np.eye(4);tcp[:3,:3]=R.from_rotvec(row['tcp'][3:]).as_matrix();tcp[:3,3]=row['tcp'][:3];world=tcp@hand@T
 out.append({'sample':row,'markers':[i for i,v in selected],'inliers':len(use),'rms_px':float(np.sqrt(np.mean(err**2))),'T_base_board_template':world.tolist()});print(row['index'],len(selected),np.sqrt(np.mean(err**2)),world[:3,3],flush=True)
 if len(out)>=24:break
if not out:raise RuntimeError('No usable marker board observations')
Ts=np.array([r['T_base_board_template'] for r in out]);med=np.median(Ts[:,:3,3],axis=0);dist=np.linalg.norm(Ts[:,:3,3]-med,axis=1);keep=dist<.015
M=np.eye(4);M[:3,3]=np.median(Ts[keep,:3,3],axis=0);M[:3,:3]=R.from_matrix(Ts[keep,:3,:3]).mean().as_matrix();ang=np.rad2deg(R.from_matrix(M[:3,:3].T@Ts[:,:3,:3]).magnitude());report={'T_base_board_template':M.tolist(),'observations':out,'position_residuals_m':dist.tolist(),'rotation_residuals_deg':ang.tolist(),'accepted_observation_indices':np.flatnonzero(keep).tolist(),'template_marker_ids':list(template),'template_from':'marker geometry derived from multiple CURRENT VIDEO checkerboard homographies (10mm spacing), not old global photograph; independent of board world pose','source_recording':str(p),'camera_intrinsics':c,'limitations':['existing policy-recording image/state time alignment, not a new hardware-triggered stationary capture','template planar rigidity assumed; reprojection validation and multi-pose consistency included'],'motion_commands_sent':False};Path('/dev/shm/current_board_registration.json').write_text(json.dumps(report,indent=2))
remote='/data/user/TwinAligner/project/auto_collect/demo/261115/video_multiview';subprocess.run(['scp','-q','-P','31086','/dev/shm/current_board_registration.json','pcl@192.168.251.34:'+remote+'/'],check=True)
print('REGISTERED',M.tolist(),'max spread',float(dist.max()),flush=True)
