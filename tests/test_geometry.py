import sys,json,unittest
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parents[1];sys.path.insert(0,str(P/'scripts'))
from plan_views import generate,look_at
class Geometry(unittest.TestCase):
 def test_camera_control_roundtrip(self):
  profile=json.loads((P/'configs/scan_profile.json').read_text());plan=generate(profile);h=np.array(profile['T_control_camera'])
  for v in plan['views']:
   camera=np.array(v['T_base_camera']);control=np.array(v['T_base_control'])
   np.testing.assert_allclose(control@h,camera,atol=1e-10)
   np.testing.assert_allclose(camera[:3,:3].T@camera[:3,:3],np.eye(3),atol=1e-10)
   self.assertGreater(np.linalg.det(camera[:3,:3]),.9999)
 def test_target_in_front_and_center(self):
  pos=np.array([.2,-.3,.4]);target=np.array([0.,-.5,0.]);t=look_at(pos,target,.3)
  local=t[:3,:3].T@(target-pos)
  np.testing.assert_allclose(local[:2],0,atol=1e-10);self.assertGreater(local[2],0)
if __name__=='__main__':unittest.main()
