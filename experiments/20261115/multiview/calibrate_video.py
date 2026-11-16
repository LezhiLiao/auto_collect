from pathlib import Path
import cv2,numpy as np,json
p=Path('/data/user/TwinAligner/project/auto_collect/demo/261115/video_multiview');ds=[d for d in json.loads((p/'board_detections.json').read_text()) if d['detected']];obj=np.zeros((88,3),np.float32);obj[:,:2]=np.mgrid[0:11,0:8].T.reshape(-1,2)*.01
corners=[np.array(d['corners_px'],np.float32).reshape(-1,1,2) for d in ds]
# Avoid fitting poorly constrained distortion/principal point from a small board at image edge.
K=np.array([[1000.,0,640],[0,1000.,360],[0,0,1.]])
flags=cv2.CALIB_USE_INTRINSIC_GUESS|cv2.CALIB_FIX_PRINCIPAL_POINT|cv2.CALIB_FIX_ASPECT_RATIO|cv2.CALIB_ZERO_TANGENT_DIST|cv2.CALIB_FIX_K1|cv2.CALIB_FIX_K2|cv2.CALIB_FIX_K3
rms,K,dist,rv,tv=cv2.calibrateCamera([obj]*len(ds),corners,(1280,720),K,None,flags=flags)
world=np.array(json.loads((p.parent/'capture_20261115_073136_utc/261115_fresh_calibration/actual_run_01/calibration_audit.json').read_text())['T_base_board_from_training']);flip=np.eye(4);flip[:3,:3]=np.diag([-1,-1,1]);flip[:3,3]=[.1,.07,0];trials=[]
for nm,F in [('normal',np.eye(4)),('flip180',flip)]:
 T=np.eye(4);T[:3,:3]=cv2.Rodrigues(rv[0])[0];T[:3,3]=tv[0].ravel();basecam=world@F@np.linalg.inv(T);pc=np.linalg.inv(basecam)@np.array([0,0,0,1]);uv=(K@pc[:3])[:2]/pc[2];trials.append({'ordering':nm,'base_origin_projected_px':uv.tolist(),'error_to_observed_base_px':float(np.linalg.norm(uv-[425,452]))})
chosen=min(trials,key=lambda d:d['error_to_observed_base_px'])['ordering'];F=np.eye(4) if chosen=='normal' else flip
rows=[]
for dd,rr,tt in zip(ds,rv,tv):
 T=np.eye(4);T[:3,:3]=cv2.Rodrigues(rr)[0];T[:3,3]=tt.ravel();pr=cv2.projectPoints(obj,rr,tt,K,dist)[0];r=float(np.sqrt(np.mean(np.sum((pr-np.array(dd['corners_px']).reshape(-1,1,2))**2,axis=-1))));rows.append({'file':dd['file'],'T_camera_board_detected':T.tolist(),'T_base_camera':(world@F@np.linalg.inv(T)).tolist(),'rms_px':r})
result={'rms_px':rms,'K':K.tolist(),'distortion':dist.tolist(),'board_size':[11,8],'square_size_m':.01,'ordering_trials':trials,'chosen_ordering':chosen,'rows':rows,'assumptions':['principal point fixed at image centre; square pixels; zero distortion','board and robot base relationship inherited from fresh calibration; must verify physical board unchanged','video objects may differ from old photograph; do not reuse old target centres']};(p/'video_calibration.json').write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2))
