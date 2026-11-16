"""Held-out reprojection and old/new comparison; no robot connection."""
import argparse,json
from pathlib import Path
import cv2,numpy as np,pyrealsense2 as rs
from scipy.spatial.transform import Rotation as R
p=argparse.ArgumentParser();p.add_argument('session',type=Path);a=p.parse_args()
result=json.loads((a.session/'fresh_handeye_result.json').read_text())
rows=[s for s in json.loads((a.session/'samples.json').read_text())['samples'] if 'proposal_view_id' in s]
g=np.array([s['T_base_control'] for s in rows]);b=np.array([s['T_camera_board'] for s in rows]);x=np.array(result['T_tcp_wrist_camera'])
train=result['training_indices'];boards=g@x@b
world=np.eye(4);world[:3,:3]=R.from_matrix(boards[train,:3,:3]).mean().as_matrix();world[:3,3]=np.median(boards[train,:3,3],axis=0)
obj=np.ones((88,4));obj[:,:2]=np.mgrid[0:11,0:8].T.reshape(-1,2)*.010;obj[:,2]=0
errors=[]
for k in result['heldout_indices']:
 s=rows[k];i=s['intrinsics'];intr=rs.intrinsics()
 for key in ['width','height','fx','fy','ppx','ppy','coeffs']:setattr(intr,key,i[key])
 if i['model']=='distortion.inverse_brown_conrady':intr.model=rs.distortion.inverse_brown_conrady
 elif i['model']=='distortion.brown_conrady':intr.model=rs.distortion.brown_conrady
 else:raise ValueError('unsupported distortion')
 rays=np.array([rs.rs2_deproject_pixel_to_point(intr,v,1.) for v in s['corners_px']]);measured=rays[:,:2]/rays[:,2:]
 pred=(np.linalg.inv(g[k]@x)@world@obj.T).T
 if np.any(pred[:,2]<=0):raise ValueError('predicted board behind camera')
 err=np.linalg.norm((pred[:,:2]/pred[:,2,None]-measured)*[i['fx'],i['fy']],axis=1)
 errors.append({'sample_index':k,'image':s['image'],'rms_equivalent_undistorted_px':float(np.sqrt(np.mean(err**2))),'p95_equivalent_undistorted_px':float(np.percentile(err,95)),'max_equivalent_undistorted_px':float(err.max())})
old=np.array(json.loads((Path(__file__).parent/'historical_camera_extrinsics.json').read_text())['transforms']['tcp_T_wrist_camera'])
compare={'translation_difference_mm':float(np.linalg.norm(x[:3,3]-old[:3,3])*1000),'rotation_difference_deg':float(np.rad2deg(R.from_matrix(old[:3,:3].T@x[:3,:3]).magnitude()))}
passed=bool(result['heldout_consistency_passed'] and max(e['rms_equivalent_undistorted_px'] for e in errors)<2.)
audit={'status':'fresh_handeye_passed_local_holdout_checks' if passed else 'fresh_handeye_rejected_holdout_checks','heldout_reprojection':errors,'threshold_max_heldout_rms_equivalent_px':2.,'old_vs_new':compare,'sample_fit_rms_px':[s['fit_rms_equivalent_px'] for s in rows],'T_base_board_from_training':world.tolist(),'independence':'Held-out images/poses excluded from fitting hand-eye and fixed board pose; intrinsics and board geometry shared','limitations':['Local ±6 degree excitation only; broader pose validation still required for a large scan','Historical difference is diagnostic, not absolute ground truth','No fixed-camera recalibration or environment collision validation performed']}
(a.session/'calibration_audit.json').write_text(json.dumps(audit,indent=2));print(json.dumps(audit,indent=2))
