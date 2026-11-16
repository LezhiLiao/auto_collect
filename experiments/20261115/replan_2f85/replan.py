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
print('initial clearance',clearance(qa),flush=True)
candidates=[]
for dz in [0,.03,.06]:
 for az in range(0,360,45):
  target=start.copy();target[:3,3]+=np.array([.05*np.cos(np.deg2rad(az)),.05*np.sin(np.deg2rad(az)),dz])
  def err(q):
   actual=m.robot.fk(q)@m.offset;return np.r_[(actual[:3,3]-target[:3,3])*5,R.from_matrix(target[:3,:3].T@actual[:3,:3]).as_rotvec()]
  sol=least_squares(err,qa,max_nfev=100);q=sol.x
  if np.linalg.norm(err(q))>.005 or not m.check(q)[0]:continue
  ok,detail=leg(qa,q,True)
  if not ok:continue
  onward,onward_detail=leg(q,qb)
  candidates.append({'q_rad':q.tolist(),'tcp_offset_base_m':(target[:3,3]-start[:3,3]).tolist(),'recovery_audit':detail,'direct_onward_pass':onward,'onward_audit':onward_detail})
  print('recovery candidate',az,dz,'onward',onward,flush=True)
(p/'recovery_candidates.json').write_text(json.dumps({'initial_clearance_m':clearance(qa),'candidates':candidates,'motion_commands_sent':False,'interpretation':'DIAGNOSTIC ONLY: initial expanded-envelope clearance is negative; monotonically separating candidates are not executable clearance passes.'},indent=2))
if not candidates:raise SystemExit('No recovery candidate; no executable route produced')
choice=next((v for v in candidates if v['direct_onward_pass']),None)
if choice is None:
 # Roadmap through existing screened capture poses, connect to any route waypoint.
 for cand in candidates:
  a=np.array(cand['q_rad'])
  for idx in np.argsort([np.linalg.norm(a-np.array(v['q_rad'])) for v in plan['views']]):
   ok,detail=leg(a,np.array(plan['views'][idx]['q_rad']))
   if ok:choice={**cand,'entry_view_index':int(idx),'onward_audit':detail};break
  if choice is not None:break
if choice is None:raise SystemExit('Recovery candidates found but no checked connection')
idx=choice.get('entry_view_index',0)
# Preserve all views without unchecked wrap: traverse to end then back to beginning.
indices=list(range(idx,len(plan['views'])))+list(range(len(plan['views'])-2,-1,-1)) if idx else list(range(len(plan['views'])))
route=[{'kind':'recovery','q_rad':choice['q_rad']},{'kind':'capture','source_index':indices[0],**plan['views'][indices[0]]}]
audits=[choice['recovery_audit'],choice['onward_audit']]
for i in indices[1:]:
 a=np.array(route[-1]['q_rad']);b=np.array(plan['views'][i]['q_rad']);ok,detail=leg(a,b)
 if not ok:raise RuntimeError('Revised model invalidates route segment '+str(i)+' '+str(detail))
 route.append({'kind':'capture','source_index':i,**plan['views'][i]});audits.append(detail)
report={'initial_state':state,'route':route,'segment_audits':audits,'unique_capture_views':len(set(indices)),'capture_stops':len(indices),'entry_source_view_index':idx,'motion_commands_sent':False,'standard_clearance_pass_at_initial_pose':False,'recovery_exception':'Initial expanded-envelope clearance fails. Monotonic separation is diagnostic only and does not authorize execution.','real_execution_ready':False,'model_notes':'User-confirmed 2F85 nominal fully-open mesh component capsules expanded 15mm +2.5mm sampling; nominal mounting checked against visible depth only; camera bracket remains 75mm sphere; cable sweep incomplete'}
(p/'replanned_trajectory.json').write_text(json.dumps(report,indent=2));print('REPLAN SAVED',len(route),'stops',idx,flush=True)
