"""Solve fresh measured samples; report held-out board consistency. No robot API."""
import argparse,json
from pathlib import Path
import cv2,numpy as np
from scipy.spatial.transform import Rotation as R

def solve(samples):
 samples=[s for s in samples if 'proposal_view_id' in s]
 if len(samples)!=12:raise ValueError('Require all 12 planned stationary observations')
 # One extreme orientation per wrist axis is held out from fitting.
 hold=[2,6,10];train=[i for i in range(12) if i not in hold]
 g=np.array([s['T_base_control'] for s in samples]);b=np.array([s['T_camera_board'] for s in samples])
 axes=(R.from_matrix(g[train[0],:3,:3]).inv()*R.from_matrix(g[train,:3,:3])).as_rotvec()
 sv=np.linalg.svd(axes,compute_uv=False)
 if sv[1]<.1:raise ValueError('insufficient independent rotational excitation')
 r,t=cv2.calibrateHandEye(g[train,:3,:3],g[train,:3,3],b[train,:3,:3],b[train,:3,3],method=cv2.CALIB_HAND_EYE_PARK)
 x=np.eye(4);x[:3,:3]=r;x[:3,3]=t.ravel()
 if not np.all(np.isfinite(x)) or not np.allclose(r.T@r,np.eye(3),atol=1e-5) or np.linalg.det(r)<.999:raise ValueError('invalid solution')
 if np.linalg.norm(x[:3,3])>.5:raise ValueError('implausible camera offset')
 boards=g@x@b;center=np.median(boards[train,:3,3],axis=0);mean=R.from_matrix(boards[train,:3,:3]).mean()
 pos=np.linalg.norm(boards[:,:3,3]-center,axis=1);ang=np.rad2deg((mean.inv()*R.from_matrix(boards[:,:3,:3])).magnitude())
 passed=bool(max(pos[hold])<.003 and max(ang[hold])<1.)
 return {'T_tcp_wrist_camera':x.tolist(),'method':'PARK','board_inner_corners':[11,8],'square_size_m':.010,'training_indices':train,'heldout_indices':hold,'rotation_excitation_singular_values_rad':sv.tolist(),'board_consistency_translation_m':pos.tolist(),'board_consistency_rotation_deg':ang.tolist(),'heldout_consistency_passed':passed,'status':'estimated_requires_independent_reprojection_and_scene_validation' if passed else 'rejected_heldout_consistency','limitations':['Heldout board consistency is not an independent image reprojection validation','No fixed-camera calibration is inferred','This result alone does not certify collision safety']}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('session',type=Path);a=p.parse_args()
 status=json.loads((a.session/'status.json').read_text())
 if not status['acquisition_complete']:raise ValueError('acquisition incomplete')
 result=solve(json.loads((a.session/'samples.json').read_text())['samples'])
 (a.session/'fresh_handeye_result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
