"""Estimate control-to-camera from fixed-board observations; metres, column transforms.
Input samples: T_base_control, T_camera_board. Does not command a robot.
"""
import json,argparse
from pathlib import Path
import numpy as np,cv2
from scipy.spatial.transform import Rotation

def estimate(samples):
 if len(samples)<8:raise ValueError('Need at least eight diverse board observations')
 g=np.array([s['T_base_control'] for s in samples]);b=np.array([s['T_camera_board'] for s in samples])
 for t in [*g,*b]:
  if t.shape!=(4,4) or not np.all(np.isfinite(t)) or not np.allclose(t[3],[0,0,0,1]):raise ValueError('Invalid transform')
  if not np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-5) or np.linalg.det(t[:3,:3])<.999:raise ValueError('Invalid rotation')
 axes=np.array([(Rotation.from_matrix(g[0,:3,:3]).inv()*Rotation.from_matrix(t[:3,:3])).as_rotvec() for t in g[1:]])
 singular=np.linalg.svd(axes,compute_uv=False)
 if singular[1]<.1:raise ValueError('Insufficient independent rotational excitation')
 r,t=cv2.calibrateHandEye(g[:,:3,:3],g[:,:3,3],b[:,:3,:3],b[:,:3,3],method=cv2.CALIB_HAND_EYE_PARK)
 x=np.eye(4);x[:3,:3]=r;x[:3,3]=t.ravel()
 if not np.all(np.isfinite(x)):raise ValueError('Hand-eye solver returned nonfinite transform')
 boards=g@x@b;center=np.median(boards[:,:3,3],axis=0);rots=Rotation.from_matrix(boards[:,:3,:3]);mean=rots.mean()
 return {'T_control_camera':x.tolist(),'rotation_excitation_singular_values_rad':singular.tolist(),'board_translation_residual_m':np.linalg.norm(boards[:,:3,3]-center,axis=1).tolist(),'board_rotation_residual_deg':np.rad2deg((mean.inv()*rots).magnitude()).tolist(),'status':'estimated_requires_independent_reprojection_validation','sample_count':len(samples)}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('input',type=Path);p.add_argument('output',type=Path);a=p.parse_args();a.output.write_text(json.dumps(estimate(json.loads(a.input.read_text())['samples']),indent=2))
