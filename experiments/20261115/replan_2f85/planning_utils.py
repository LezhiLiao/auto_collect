import json,numpy as np,time
from pathlib import Path
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R
import check_model as m
p=Path('/dev/shm/replan_2f85');state=json.load(open('/dev/shm/replan_live_state.json'));qa=np.array(state['q_rad']);start=m.robot.pose(state['tcp_base_m_rad']);plan=json.load(open('/dev/shm/video_plan/video_trajectory_plan.json'));qb=np.array(plan['views'][0]['q_rad'])
def clearance(q):
 return min(float(m.tree.query(pts)[0].min()-r-m.pad) for _,_,pts,r in m.robot.geoms(q))
def leg(a,b,recovery=False):
 n=max(2,int(np.max(abs(b-a))/.005)+2);last=clearance(a);minimum=999.;floor=last
 for f in np.linspace(0,1,n):
  q=a+(b-a)*f;ok,why,detail=m.robot.check(q)
  if not ok:return False,{'reason':why,'detail':detail,'fraction':float(f)}
  c=clearance(q);minimum=min(minimum,c)
  if recovery:
   if c<floor-.0001 or c<last-.0003:return False,{'reason':'recovery_does_not_increase_clearance','clearance':c}
  elif c<.015:return False,{'reason':'support_clearance','clearance':c}
  last=c
 return True,{'samples':n,'minimum_support_clearance_after_7cm_padding_m':minimum,'final_support_clearance_m':last,'recovery':recovery}
