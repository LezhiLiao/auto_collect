from pathlib import Path
import json,math,time,collections,itertools,yaml
import numpy as np
from robot_model import Robot,ROOT
cfg=yaml.safe_load((ROOT/'config.yaml').read_text());out=ROOT/'outputs'
raw=json.loads((out/'candidates.json').read_text());views=raw['accepted']
robot=Robot();rng=np.random.default_rng(20261201)
for v in views:
 if v.get('screen',{}).get('near_contact_minimum_m')==1.:v['screen']['near_contact_minimum_m']=None
def band(v):return 'low' if v['elevation_deg']<=25 else ('middle' if v['elevation_deg']<60 else 'high')
groups=collections.defaultdict(list)
for v in views:groups[(v['target'],v['azimuth_deg'],band(v))].append(v)
selected=[]
for key,rows in groups.items():
 target,az,b=key
 desired_dist={'low':.16,'middle':.24,'high':.34}[b]
 desired_el={'low':15,'middle':40,'high':80 if az%30==0 else 60}[b]
 # The near-distance and elevation layers are explicit requirements; do not let
 # a larger count of visible box samples erase low-angle or close-up layers.
 selected.append(min(rows,key=lambda v:(abs(v['distance_m']-desired_dist),abs(v['elevation_deg']-desired_el),-len(v['visible_patches']))))
high_close=collections.defaultdict(list)
for v in views:
 if v['elevation_deg']>=60 and v['azimuth_deg']%cfg['selection']['high_near_azimuth_step_deg']==0:
  high_close[(v['target'],v['azimuth_deg'])].append(v)
chosen_ids={v['id'] for v in selected}
for rows in high_close.values():
 v=min(rows,key=lambda v:(v['distance_m'],abs(v['elevation_deg']-80),-len(v['visible_patches'])))
 if v['id'] not in chosen_ids:selected.append(v);chosen_ids.add(v['id'])
assert len(selected)<=cfg['stopping']['max_capture_views'],len(selected)
def near(q,reference):
 q=np.array(q,float).copy();ref=np.array(reference)
 for j in range(6):
  options=q[j]+2*np.pi*np.arange(-2,3)
  options=options[(options>robot.limits[j,0]+.002)&(options<robot.limits[j,1]-.002)]
  if len(options):q[j]=options[np.argmin(abs(options-ref[j]))]
 return q
def trace(nodes,parents,i):
 result=[]
 while i>=0:result.append(nodes[i]);i=parents[i]
 return result[::-1]
def rrt(a,b,seconds=3):
 ta=[np.array(a)];tb=[np.array(b)];pa=[-1];pb=[-1];forward=True;end=time.time()+seconds
 lo=np.maximum(np.minimum(a,b)-.9,robot.limits[:,0]+.01);hi=np.minimum(np.maximum(a,b)+.9,robot.limits[:,1]-.01)
 def extend(nodes,parents,target):
  qs=np.array(nodes);j=int(np.argmin(np.linalg.norm(qs-target,axis=1)));dq=target-qs[j];norm=np.linalg.norm(dq)
  q=target.copy() if norm<.22 else qs[j]+dq/norm*.22
  if not robot.edge(qs[j],q,step=.01)[0]:return None,False
  nodes.append(q);parents.append(j);return len(nodes)-1,norm<=.22
 for iteration in range(1400):
  if time.time()>end:break
  sample=tb[0] if rng.random()<.22 else rng.uniform(lo,hi)
  ia,_=extend(ta,pa,sample)
  if ia is not None:
   for _ in range(50):
    ib,reached=extend(tb,pb,ta[ia])
    if ib is None:break
    if reached:
     path=trace(ta,pa,ia)+trace(tb,pb,ib)[::-1][1:]
     return path if forward else path[::-1]
  ta,tb=tb,ta;pa,pb=pb,pa;forward=not forward
 return None
live_q=np.array(json.loads((ROOT/'inputs/live_start.json').read_text())['q_rad'])
start=min(selected,key=lambda v:np.linalg.norm(near(v['q_rad'],live_q)-live_q))
remaining=[v for v in selected if v['id']!=start['id']]
current=np.array(start['q_rad']);captures=[dict(start,sequence=0,q_rad=current.tolist())]
legs=[];unconnected=[];progress=[];t0=time.time()
anchors=sorted(views,key=lambda v:-v['T_base_camera'][2][3])[:24]
while remaining:
 ranked=sorted([(np.linalg.norm((near(v['q_rad'],current)-current)*[1,1,1,.7,.55,.45]),i,near(v['q_rad'],current)) for i,v in enumerate(remaining)],key=lambda x:x[0])
 chosen=None;path=None;method=None
 for _,i,q in ranked[:18]:
  ok,info=robot.edge(current,q)
  if ok:chosen=i;path=[current.copy(),q];method='joint_linear';break
 if path is None:
  for _,i,q in ranked[:3]:
   # Try a high-view portal before sampling a configuration-space detour.
   for anchor in anchors[::3]:
    aq=near(anchor['q_rad'],current)
    if robot.edge(current,aq)[0] and robot.edge(aq,q)[0]:
     path=[current.copy(),aq,q];chosen=i;method='high_view_portal';break
   if path is not None:break
   path=rrt(current,q,seconds=3)
   if path is not None:chosen=i;method='rrt_connect';break
 if path is None:
  # Keep explicit evidence of disconnected endpoint candidates; never draw unchecked bridges.
  _,i,q=ranked[0];v=remaining.pop(i);unconnected.append(dict(view_id=v['id'],target=v['target'],azimuth_deg=v['azimuth_deg'],elevation_deg=v['elevation_deg'],reason='no_checked_connection_found'))
  continue
 # Shorten RRT paths only across checked edges.
 if len(path)>2:
  shortened=[path[0]];i=0
  while i<len(path)-1:
   goal=len(path)-1
   while goal>i+1 and not robot.edge(path[i],path[goal])[0]:goal-=1
   shortened.append(path[goal]);i=goal
  path=shortened
 for a,b in zip(path[:-1],path[1:]):assert robot.edge(a,b)[0]
 v=remaining.pop(chosen);current=np.array(path[-1]);robot.set(current)
 actual=robot.camera_pose()
 v=dict(v,sequence=len(captures),q_rad=current.tolist(),T_base_camera=actual.tolist())
 legs.append(dict(from_sequence=len(captures)-1,to_sequence=len(captures),method=method,control_q_rad=[q.tolist() for q in path]))
 captures.append(v)
 if len(captures)%40==0:
  status=dict(stage='route',connected=len(captures),remaining=len(remaining),unconnected=len(unconnected),elapsed_s=round(time.time()-t0,1))
  (out/'route_progress.json').write_text(json.dumps(status));print(status,flush=True)
dense=[];capture_indices=[0];dense.append(dict(q_rad=captures[0]['q_rad'],camera_position_m=np.array(captures[0]['T_base_camera'])[:3,3].tolist(),capture_sequence=0))
for leg in legs:
 for a,b in zip(leg['control_q_rad'][:-1],leg['control_q_rad'][1:]):
  a=np.array(a);b=np.array(b);n=max(2,int(np.ceil(np.max(abs(b-a))/.01))+1)
  for f in np.linspace(0,1,n)[1:]:
   q=a+(b-a)*f;ok,info=robot.check(q);assert ok,info
   dense.append(dict(q_rad=q.tolist(),camera_position_m=robot.camera_pose()[:3,3].tolist(),capture_sequence=None))
 dense[-1]['capture_sequence']=leg['to_sequence'];capture_indices.append(len(dense)-1)
patches=raw['patches'];coverage={}
table_z=json.loads((ROOT/'../../scene/scene_boxes.json').read_text())['frame']['table_surface_z_m']
for target,p in patches.items():
 cv=[v for v in captures if v['target']==target];counts=np.zeros(len(p['points']),int);directions=[set() for _ in p['points']]
 for v in cv:
  for i in v['visible_patches']:counts[i]+=1;directions[i].add((v['azimuth_deg']//30,band(v)))
 face_stats={}
 for face in sorted(set(p['faces'])):
  ids=[i for i,f in enumerate(p['faces']) if f==face]
  face_stats[face]=dict(samples=len(ids),seen=int(np.sum(counts[ids]>0)),seen_from_3_direction_bins=sum(len(directions[i])>=3 for i in ids))
 az=sorted(set(v['azimuth_deg'] for v in cv))
 gap=max(np.diff(az+[az[0]+360])) if az else 360
 coverage[target]=dict(capture_views=len(cv),low_views=sum(band(v)=='low' for v in cv),middle_views=sum(band(v)=='middle' for v in cv),high_views=sum(band(v)=='high' for v in cv),close_views=sum(v['distance_m']<=.18 for v in cv),low_close_views=sum(v['distance_m']<=.18 and band(v)=='low' for v in cv),high_close_views=sum(v['distance_m']<=.18 and band(v)=='high' for v in cv),faces=face_stats,proxy_sample_coverage=float(np.mean(counts>0)),proxy_samples_seen_from_3_direction_bins=sum(len(x)>=3 for x in directions),proxy_samples=len(counts),azimuth_sectors=az,largest_azimuth_gap_deg=int(gap),camera_height_above_table_m=[float(min(v['T_base_camera'][2][3]-table_z for v in cv)),float(max(v['T_base_camera'][2][3]-table_z for v in cv))] if cv else None,distance_m=sorted(set(v['distance_m'] for v in cv)),elevation_deg=sorted(set(v['elevation_deg'] for v in cv)))
points=np.array([p['camera_position_m'] for p in dense]);length=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())
summary=dict(status='offline_connected_preview',candidate_view_groups=len(raw['accepted'])+len(raw['rejected']),feasible_view_groups=len(raw['accepted']),selected_before_connection=len(selected),planned_capture_views=len(captures),unconnected=len(unconnected),path_configuration_samples=len(dense),camera_path_length_m=length,connections=dict(collections.Counter(l['method'] for l in legs)),camera_height_above_table_m=[float(points[:,2].min()-table_z),float(points[:,2].max()-table_z)],capture_camera_height_above_table_m=[float(min(v['T_base_camera'][2][3]-table_z for v in captures)),float(max(v['T_base_camera'][2][3]-table_z for v in captures))],elapsed_s=time.time()-t0)
result=dict(schema_version='test2.camera_scan.v1',summary=summary,config=cfg,handeye_source=json.loads((ROOT/'inputs/handeye.json').read_text()),captures=captures,legs=legs,path_dense=dense,capture_dense_indices=capture_indices,unconnected_views=unconnected,coverage=coverage,hardware_execution=False,live_start_connection='not planned; no measured live start state supplied',joint_convention='native joint coordinates of supplied USD; mapping to real controller has not been validated',timing='geometric path only; no controller time parameterization',collision_scope='sampled convex collision model and coarse scene at <=0.025 rad per joint; not continuous swept-volume certification',coverage_scope='45 proxy-box surface samples per object; underside excluded; not measured real-surface coverage',cables='scene cable_unknown excluded per user guarantee; combined D415/tool envelope retained',global_optimum_claimed=False)
(out/'camera_scan_plan.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
(out/'coverage_report.json').write_text(json.dumps(dict(summary=summary,objects=coverage,unconnected=unconnected),ensure_ascii=False,indent=2))
(out/'route_progress.json').write_text(json.dumps(dict(stage='route_complete',**summary)))
print('ROUTE_COMPLETE',summary,flush=True)
