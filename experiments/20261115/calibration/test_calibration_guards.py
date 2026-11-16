import copy,json,unittest
from pathlib import Path
from unittest.mock import Mock,patch
import numpy as np
from run_calibration import validate,move
class Guards(unittest.TestCase):
 def setUp(self):self.plan=json.loads((Path(__file__).parent/'calibration_motion_proposal.json').read_text())
 def test_accept_plan(self):validate(self.plan)
 def test_reject_arm_motion(self):
  p=copy.deepcopy(self.plan);p['views'][1]['q_rad'][0]+=.01
  with self.assertRaises(ValueError):validate(p)
 def test_reject_missing_return(self):
  p=copy.deepcopy(self.plan);p['views']=p['views'][:-1]
  with self.assertRaises(ValueError):validate(p)
 def test_reject_abnormal_initial_state_before_command(self):
  q=validate(self.plan);c=Mock()
  with patch('run_calibration.state',return_value={'q_rad':q.tolist(),'qd_rad_s':[0]*6,'safety_mode':3}):
   with self.assertRaises(RuntimeError):move(None,c,q+.001,q)
  c.moveJ.assert_not_called()
 def test_reject_unexpected_arm_motion(self):
  q=validate(self.plan);target=q.copy();target[3]+=.02;c=Mock();c.moveJ.return_value=True
  a={'q_rad':q.tolist(),'qd_rad_s':[0]*6,'safety_mode':1};qbad=q.copy();qbad[0]+=.001;b={**a,'q_rad':qbad.tolist()}
  with patch('run_calibration.state',side_effect=[a,b]):
   with self.assertRaisesRegex(RuntimeError,'stationary arm joints'):move(None,c,target,q)
if __name__=='__main__':unittest.main()
