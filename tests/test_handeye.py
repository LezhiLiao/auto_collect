import unittest,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from calibrate_handeye import estimate
class Handeye(unittest.TestCase):
 def test_known_transform(self):
  rng=np.random.default_rng(42);x=np.eye(4);x[:3,:3]=Rotation.from_rotvec([.2,.1,-.3]).as_matrix();x[:3,3]=[.01,-.08,.055];board=np.eye(4);board[:3,3]=[.1,-.5,0]
  samples=[]
  for _ in range(16):
   g=np.eye(4);g[:3,:3]=Rotation.from_rotvec(rng.normal(0,.25,3)).as_matrix();g[:3,3]=rng.normal(0,.05,3)+[0,-.5,.3]
   samples.append({'T_base_control':g.tolist(),'T_camera_board':(np.linalg.inv(x)@np.linalg.inv(g)@board).tolist()})
  np.testing.assert_allclose(estimate(samples)['T_control_camera'],x,atol=1e-8)
 def test_degenerate_rejected(self):
  with self.assertRaises(ValueError):estimate([{'T_base_control':np.eye(4).tolist(),'T_camera_board':np.eye(4).tolist()}]*8)
