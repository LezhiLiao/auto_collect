"""Conservative offline screening under explicit photo-derived assumptions. No motion."""
from pathlib import Path
import json,sys,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation as R
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parent/'261115_fresh_calibration'))
from prepare_plan import fk,pose,transform,xml
pre=root.parent/'261115_object_scan_preflight'
meta=json.loads((pre/'camera_preflight.json').read_text())['cameras']['wrist'];q0=np.array(meta['state_after']['q_rad']);tcp0=pose(meta['state_after']['tcp_base_m_rad']);offset=np.linalg.inv(fk(q0))@tcp0
plane=json.loads((pre/'observed_table_plane.json').read_text());n=np.array(plane['plane_base_normal']);d=plane['offset_m']
# The operator identifies the support as X+; photo puts it away from the base.
# Exclude both signs of Y because stated and historical signs disagree.
boxes=[(np.array([0.,-1.5,-.12]),np.array([1.5,-.15,.9])),(np.array([0.,.15,-.12]),np.array([1.5,1.5,.9]))]
object_est=json.loads((pre/'object_surface_estimates.json').read_text())['wrist']
object_boxes=[]
for label,ob in object_est.items():
 lo=np.array(ob['visible_surface_p05_m'])-np.array([.015,.015,.01]);hi=np.array(ob['visible_surface_p95_m'])+np.array([.015,.015,.015])
 lo[2]=min(lo[2],-.02);object_boxes.append((label,lo,hi))
def geoms(q):
 b=xml.find('worldbody/body');t=np.eye(4);idx=0;out=[]
 while b is not None:
  t=t@transform(b.get('pos'),b.get('quat'));j=b.find('joint')
  if j is not None:
   ax=np.array([float(x) for x in j.get('axis','0 1 0').split()]);u=np.eye(4);u[:3,:3]=R.from_rotvec(ax*q[idx]).as_matrix();t=t@u;idx+=1
  for g in b.findall('geom'):
   if g.get('class') not in ('collision','eef_collision'):continue
   s=[float(x) for x in g.get('size').split()];tt=t@transform(g.get('pos'),g.get('quat'))
   radius=s[0]+.01;half=s[1] if len(s)>1 else 0
   points=tt[:3,3]+np.linspace(-half,half,max(2,int(half*2/.01)+2))[:,None]*tt[:3,2]
   out.append((idx,b.get('name'),points,radius))
  b=b.find('body')
 tcp=fk(q)@offset;center=tcp[:3,3]+tcp[:3,:3]@np.array([0,0,.10])
 
 for name,zlo,zhi,radius in [('assumed_gripper_body',.02,.09,.055),('assumed_open_fingers',.10,.19,.085)]:
  points=tcp[:3,3]+np.linspace(zlo,zhi,12)[:,None]*tcp[:3,2]
  out.append((7,name,points,radius))
 hand=np.array(json.loads((root.parent/'261115_fresh_calibration/actual_run_01/fresh_handeye_result.json').read_text())['T_tcp_wrist_camera'])
 cam=tcp@hand;out.append((7,'assumed_camera_bracket',cam[None,:3,3],.075))
 return out

BASE_GEOMS=geoms(q0)
def check(q):
 gs=geoms(q);min_table=999.;min_keepout=999.;min_self=999.
 for gi,(depth,name,pts,r) in enumerate(gs):
  # Shoulder/base mounting interfaces are fixed in position and intentionally near table.
  h=float(np.min(pts@n+d)-r-.005)
  if depth>=2:
   min_table=min(min_table,h)
   if h<.025:return False,'table_envelope',{'link':name,'clearance_m':h}
  for label,lo,hi in object_boxes:
   val=float((np.linalg.norm(np.maximum(np.maximum(lo-pts,pts-hi),0),axis=1)-r-.005).min())
   if val<.015:return False,'object_envelope',{'link':name,'object':label,'clearance_m':val}
  for lo,hi in boxes:
   if np.max(np.abs(pts-BASE_GEOMS[gi][2]))<1e-9:continue # stationary occupied geometry, not moved into keepout
   dist=np.linalg.norm(np.maximum(np.maximum(lo-pts,pts-hi),0),axis=1)-r-.005
   val=float(dist.min());min_keepout=min(min_keepout,val)
   if val<.025:return False,'photo_keepout_envelope',{'link':name,'clearance_m':val}
 for i,(di,ni,pi,ri) in enumerate(gs):
  for dj,nj,pj,rj in gs[i+1:]:
   if abs(di-dj)<=2:continue # near-neighbor mechanism contacts excluded, not certified
   val=float(np.min(np.linalg.norm(pi[:,None]-pj[None,:],axis=-1))-ri-rj-.01);min_self=min(min_self,val)
   if val<.015:return False,'self_envelope',{'links':[ni,nj],'clearance_m':val}
 return True,'passed_approximate_screen',{'table_clearance_m':min_table,'keepout_clearance_m':min_keepout,'nonneighbor_clearance_m':min_self}
if __name__=='__main__':
 print('center check',check(q0),flush=True)
 plan=json.loads((root/'offcenter_candidates.json').read_text());accepted=[];rejected=[]
 for idx,v in enumerate(plan['candidates']):
  q=np.array(v['q_rad']);ok=True;detail={}
  for alpha in np.linspace(0,1,max(2,int(np.max(np.abs(q-q0))/.005)+2)):
   ok,reason,detail=check(q0+(q-q0)*alpha)
   if not ok:break
  row={**v,'source_candidate_index':idx,'screen':reason,'screen_detail':detail}
  if ok:row['transition']='center -> view -> same center';accepted.append(row)
  else:row['failed_transition_fraction']=float(alpha);rejected.append(row)
 report={'status':'approximate_collision_screen_only','real_execution_ready':False,'motion_commands_sent':False,'center_check':check(q0),'accepted':accepted,'rejected':rejected,'photo_keepout_boxes_m':[{'min':lo.tolist(),'max':hi.tolist()} for lo,hi in boxes],'object_boxes_m':[{'name':label,'min':lo.tolist(),'max':hi.tolist()} for label,lo,hi in object_boxes],'assumptions':['Observed surface boxes expanded 15 mm laterally/upward, partial-object extents may still be incomplete','User X+ direction applied as a broad reserved half-workspace, with both Y signs reserved beyond base zone','Support and all cables are assumed wholly inside reserved region, not established from photo','Nominal link capsules expanded 10 mm; assumed gripper body capsule radius 55 mm z=20..90 mm, fingers radius 85 mm z=100..190 mm, camera/bracket sphere radius 75 mm; dimensions not fully measured','Near-neighbor links within two chain levels excluded; full mesh self-collision not validated','Joint interpolation sampled at <=0.005 rad; stationary occupied geometry excluded from photo keepout tests; continuous sweep proof not provided','New hand-eye validated only near calibration pose; wide-pose validity not established'],'accepted_count':len(accepted),'rejected_count':len(rejected)}
 (root/'offcenter_path_screen.json').write_text(json.dumps(report,indent=2));print('accepted',len(accepted),'rejected',len(rejected))
