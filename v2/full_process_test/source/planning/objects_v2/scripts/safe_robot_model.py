from robot_model import Robot as BaseRobot,ROOT
import sys,json,numpy as np
sys.path.insert(0,str(ROOT.parents[1]/'scripts'))
from audit_motion_singularity_winding import quality,jacobians
POLICY=json.loads((ROOT/'inputs/motion_policy.json').read_text())
class Robot(BaseRobot):
 def __init__(self):
  super().__init__()
  self.limits[2]=np.radians(POLICY['elbow_range_deg'])
  self.limits[4]=np.radians(POLICY['wrist2_range_deg'])
  self.limits[5]=POLICY['wrist3_reference_rad']+np.radians([-POLICY['max_wrist3_offset_deg'],POLICY['max_wrist3_offset_deg']])
 def check(self,q,detail=False):
  q=np.asarray(q);ok,info=super().check(q,detail)
  if not ok:return ok,info
  smallest,condition=quality(q)
  if smallest[0]<POLICY['minimum_scaled_jacobian_singular_value']:return False,{'reason':'singularity_margin','smallest_scaled_singular_value':float(smallest[0])}
  return True,dict(info,smallest_scaled_singular_value=float(smallest[0]))
 def edge(self,a,b,step=.005):
  return super().edge(np.asarray(a),np.asarray(b),step)
