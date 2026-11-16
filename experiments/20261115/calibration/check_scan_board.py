"""Independent fixed-board image reprojection checks on real scan poses."""
from pathlib import Path
import json,sys
import cv2,numpy as np,pyrealsense2 as rs
root=Path(sys.argv[1]);scan=root/'scan';meta=json.loads((scan/'wrist/meta.json').read_text());i=meta['streams']['color']['intrinsics'];intr=rs.intrinsics()
for key in ['width','height','fx','fy','ppx','ppy','coeffs']:setattr(intr,key,i[key])
intr.model=rs.distortion.inverse_brown_conrady
cal=Path(__file__).resolve().parents[1]/'261115_fresh_calibration/actual_run_01/calibration_audit.json';world=np.array(json.loads(cal.read_text())['T_base_board_from_training'])
obj=np.ones((88,4));obj[:,:2]=np.mgrid[0:11,0:8].T.reshape(-1,2)*.010;obj[:,2]=0
out=[]
for s in [json.loads(l) for l in (scan/'states.jsonl').read_text().splitlines()]:
 im=cv2.imread(str(scan/'wrist/color'/f"{s['stop']:06d}.png"),0)
 found,c=cv2.findChessboardCornersSB(im,(11,8),flags=cv2.CALIB_CB_EXHAUSTIVE|cv2.CALIB_CB_ACCURACY|cv2.CALIB_CB_NORMALIZE_IMAGE)
 row={'stop':s['stop'],'target':s['target'],'board_detected':bool(found)}
 if found:
  rays=np.array([rs.rs2_deproject_pixel_to_point(intr,p.tolist(),1.) for p in c.reshape(-1,2)]);measured=rays[:,:2]/rays[:,2:]
  pred=(np.linalg.inv(np.array(s['T_base_wrist_camera']))@world@obj.T).T;uv=pred[:,:2]/pred[:,2,None]
  errors=[np.linalg.norm((uv-m)*[i['fx'],i['fy']],axis=1) for m in [measured,measured[::-1]]];e=min(errors,key=lambda x:np.mean(x*x))
  row.update(rms_equivalent_undistorted_px=float(np.sqrt(np.mean(e*e))),max_equivalent_undistorted_px=float(e.max()))
 out.append(row)
report={'rows':out,'note':'No refitting: fresh calibration and fixed board pose applied to new actual scan poses; 180-degree corner ordering ambiguity resolved by minimum residual'}
(root/'independent_board_audit.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
