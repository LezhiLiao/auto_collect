from robot_model import Robot as BaseRobot,ROOT
import sys,json,numpy as np,mujoco
sys.path.insert(0,str(ROOT.parents[1]/'scripts'))
from audit_motion_singularity_winding import quality,jacobians
POLICY=json.loads((ROOT/'inputs/motion_policy.json').read_text())
class Robot(BaseRobot):
 def __init__(self):
  super().__init__()
  assert POLICY['minimum_nonadjacent_self_clearance_m']==POLICY['minimum_environment_clearance_m']==self.environment_clearance,'Config clearance changed; regenerate policy and replan before execution'
  self.limits[2]=np.radians(POLICY['elbow_range_deg'])
  self.limits[4]=np.radians(POLICY['wrist2_range_deg'])
  self.limits[5]=POLICY['wrist3_reference_rad']+np.radians([-POLICY['max_wrist3_offset_deg'],POLICY['max_wrist3_offset_deg']])
 def check(self,q,detail=False):
  q=np.asarray(q);ok,info=super().check(q,detail)
  if not ok:return ok,info
  moving_min=None
  for c in self.d.contact[:self.d.ncon]:
   ids=[int(i) for i in c.geom]
   names=[mujoco.mj_id2name(self.m,mujoco.mjtObj.mjOBJ_GEOM,i) for i in ids]
   if any(n.startswith('env_') for n in names):continue
   bodies=[mujoco.mj_id2name(self.m,mujoco.mjtObj.mjOBJ_BODY,int(self.m.geom_bodyid[i])) for i in ids]
   key=' | '.join(sorted(bodies));near=POLICY['near_joint_clearance_m']
   threshold=near.get(key,POLICY['minimum_nonadjacent_self_clearance_m'])
   if key not in near:moving_min=float(c.dist) if moving_min is None else min(moving_min,float(c.dist))
   if c.dist<threshold:return False,{'reason':'self_clearance_v3','pair':names,'bodies':bodies,'distance_m':float(c.dist),'required_m':threshold}
  info=dict(info,nonadjacent_moving_minimum_m=moving_min)
  smallest,condition=quality(q)
  if smallest[0]<POLICY['minimum_scaled_jacobian_singular_value']:return False,{'reason':'singularity_margin','smallest_scaled_singular_value':float(smallest[0])}
  return True,dict(info,smallest_scaled_singular_value=float(smallest[0]))
 def edge(self,a,b,step=.005):
  return super().edge(np.asarray(a),np.asarray(b),step)
