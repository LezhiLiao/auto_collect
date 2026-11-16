import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from check_feasible_path import audit

class PathScreen(unittest.TestCase):
 def plan(self,start=0,end=1):return {'start_q_rad':[start],'joint_limits_rad':[[-2,2]],'waypoints':[{'q_rad':[end]}]}
 def test_interior_collision_not_hidden_by_safe_endpoints(self):
  result=audit(self.plan(),lambda q:(not .45<q[0]<.55,'obstacle',{}),.05)
  self.assertFalse(result['sampled_model_pass']);self.assertGreater(result['failure']['fraction'],0);self.assertLess(result['failure']['fraction'],1)
 def test_initial_pose_is_checked(self):
  r=audit(self.plan(),lambda q:(q[0]>.01,'initial_collision',{}));self.assertEqual(r['failure']['fraction'],0)
 def test_limit_failure_before_model(self):
  calls=[];r=audit(self.plan(start=3),lambda q:(calls.append(q) or True,'ok',{}));self.assertEqual(r['failure']['reason'],'joint_limits');self.assertFalse(calls)
 def test_pass_does_not_authorize_hardware(self):
  r=audit(self.plan(),lambda q:(True,'ok',{}));self.assertTrue(r['sampled_model_pass']);self.assertFalse(r['real_execution_ready'])
 def test_nan_rejected(self):
  with self.assertRaises(ValueError):audit(self.plan(end=float('nan')),lambda q:(True,'ok',{}))
 def test_stationary_start_checked_without_waypoints(self):
  p=self.plan();p['waypoints']=[];r=audit(p,lambda q:(False,'initial',{}));self.assertFalse(r['sampled_model_pass'])
