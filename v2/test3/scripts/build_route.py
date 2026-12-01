from pathlib import Path
import json,math,time,collections,itertools,yaml
import numpy as np
from robot_model import Robot,ROOT
cfg=yaml.safe_load((ROOT/'config.yaml').read_text());out=ROOT/'outputs'
raw=json.loads((out/'candidates.json').read_text());views=raw['accepted'];patches=raw['patches']
for v in views:v['target']=v['region']
robot=Robot();rng=np.random.default_rng(20261202)
selected=[];chosen_ids=set()
def add(v):
 if v['id'] not in chosen_ids:selected.append(v);chosen_ids.add(v['id'])
focus=collections.defaultdict(list)
for v in views:
 if v['kind']=='surface' and v['region']=='operation_area':focus[(v['anchor'],v['elevation_deg'],v['azimuth_deg'])].append(v)
for key,vs in focus.items():
 desired={35:.28,55:.40,75:.55}[key[1]]
 add(min(vs,key=lambda v:(abs(v['distance_m']-desired),-len(v['visible_patches']))))
secondary=collections.defaultdict(list)
for v in views:
 if v['kind']=='surface' and v['region']!='operation_area':secondary[v['anchor']].append(v)
for rows in secondary.values():
 best=min(rows,key=lambda v:(abs(v['distance_m']-.40),-sum(patches[i]['region']==v['region'] for i in v['visible_patches'])))
 add(best)
 alternatives=[v for v in rows if abs((v['azimuth_deg']-best['azimuth_deg']+180)%360-180)>=45]
 if alternatives:add(min(alternatives,key=lambda v:(abs(v['distance_m']-.40),-sum(patches[i]['region']==v['region'] for i in v['visible_patches']))))
seen=[set() for _ in patches]
def record(v):
 for i,b in zip(v['visible_patches'],v['direction_bins']):seen[i].add(b)
for v in selected:record(v)
weights=np.array([cfg['selection']['focus_weight'] if p['region']=='operation_area' else cfg['selection']['secondary_weight'] for p in patches])
required=np.array([cfg['selection']['focus_direction_bins'] if p['region']=='operation_area' else cfg['selection']['secondary_direction_bins'] for p in patches])
while len(selected)<cfg['selection']['max_surface_views']:
 best=None;best_gain=0.
 for v in views:
  if v['kind']!='surface' or v['id'] in chosen_ids:continue
  gain=sum(weights[i]*(1-len(seen[i])/required[i]) for i,b in zip(v['visible_patches'],v['direction_bins']) if len(seen[i])<required[i] and b not in seen[i])
  if gain>best_gain:best=v;best_gain=gain
 if best is None or best_gain<.1:break
 add(best);record(best)
context=collections.defaultdict(list)
for v in views:
 if v['kind']=='context' and len(v['visible_patches'])>=cfg['selection']['context_min_known_surface_samples']:context[v['anchor']].append(v)
for key,rows in context.items():
 chosen=[]
 for _ in range(min(cfg['selection']['max_context_views']//max(1,len(context)),len(rows))):
  choices=[v for v in rows if v['id'] not in chosen_ids]
  if not choices:break
  def score(v):
   p=np.array(v['T_base_camera'])[:3,3]
   diversity=min((np.linalg.norm(p-np.array(a['T_base_camera'])[:3,3]) for a in chosen),default=1.)
   return diversity+.003*len(v['visible_patches'])
  v=max(choices,key=score);chosen.append(v);add(v)
# User-requested fixed budget: retain overlapping, distinct camera poses.
if cfg['selection'].get('target_capture_views'):
 quotas=cfg['selection']['region_capture_targets']
 matrices=np.array([v['T_base_camera'] for v in views])
 features=np.concatenate([matrices[:,:3,3]/.15,matrices[:,:3,0]*.5,matrices[:,:3,2]],axis=1)
 distance=((features[:,None,:]-features[None,:,:])**2).sum(axis=2)
 index_by_id={v['id']:i for i,v in enumerate(views)}
 nearest=distance[:,[index_by_id[v['id']] for v in selected]].min(axis=1)
 for region,quota in quotas.items():
  while sum(v['region']==region for v in selected)<quota:
   remaining_ids=[i for i,v in enumerate(views) if v['region']==region and v['id'] not in chosen_ids and (v['kind']!='context' or len(v['visible_patches'])>=cfg['selection']['context_min_known_surface_samples'])]
   assert remaining_ids,('not enough valid distinct views',region,quota)
   i=max(remaining_ids,key=lambda i:nearest[i])
   add(views[i]);nearest=np.minimum(nearest,distance[:,i])
 assert len(selected)==cfg['selection']['target_capture_views'],len(selected)
 assert len({tuple(np.round(np.array(v['T_base_camera']).ravel(),6)) for v in selected})==len(selected)
print('SELECTED',len(selected),dict(collections.Counter(v['region'] for v in selected)),flush=True)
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
  if not robot.edge(qs[j],q,step=.025)[0]:return None,False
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
start=max(selected,key=lambda v:v['T_base_camera'][2][3])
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
# Replace endpoint proposals for which the bounded connector found no path.
# Insert a same-region alternative through an already connected nearby pose.
replaced_proposals=list(unconnected);replacement_views=[]
if replaced_proposals:
 print('REPLACE_DISCONNECTED_PROPOSALS',replaced_proposals,flush=True)
 rejected_ids={v['view_id'] for v in replaced_proposals}
 for region,quota in cfg['selection']['region_capture_targets'].items():
  while sum(v['region']==region for v in captures)<quota:
   used={v['id'] for v in captures}
   options=[v for v in views if v['region']==region and v['id'] not in used and v['id'] not in rejected_ids and (v['kind']!='context' or len(v['visible_patches'])>=cfg['selection']['context_min_known_surface_samples'])]
   ranked=[]
   for v in options:
    for i,a in enumerate(captures):
     q=near(v['q_rad'],a['q_rad']);cost=np.linalg.norm((q-np.array(a['q_rad']))*[1,1,1,.7,.55,.45])
     ranked.append((float(cost),i,v,q))
   ranked.sort(key=lambda x:x[0]);found=False
   for cost,i,v,q in ranked[:600]:
    qa=np.array(captures[i]['q_rad'])
    if not robot.edge(qa,q)[0]:continue
    first=dict(method='replacement_insert',control_q_rad=[qa.tolist(),q.tolist()])
    if i+1<len(captures):
     old=legs[i];qb=np.array(captures[i+1]['q_rad'])
     if robot.edge(q,qb)[0]:
      second=dict(method='replacement_insert',control_q_rad=[q.tolist(),qb.tolist()])
     else:
      second=dict(method='checked_return_to_existing_path',control_q_rad=[q.tolist()]+old['control_q_rad'])
     legs[i:i+1]=[first,second]
    else:legs.append(first)
    robot.set(q);new=dict(v,q_rad=q.tolist(),T_base_camera=robot.camera_pose().tolist())
    captures.insert(i+1,new)
    replacement_views.append(dict(new_view_id=v['id'],region=region,inserted_after_view_id=captures[i]['id'],joint_distance=cost))
    found=True;break
   assert found,('No connected replacement found',region)
 unconnected=[]
 for i,v in enumerate(captures):v['sequence']=i
 for i,leg in enumerate(legs):leg['from_sequence']=i;leg['to_sequence']=i+1
 print('REPLACEMENTS_COMPLETE',replacement_views,flush=True)
dense=[];capture_indices=[0];dense.append(dict(q_rad=captures[0]['q_rad'],camera_position_m=np.array(captures[0]['T_base_camera'])[:3,3].tolist(),capture_sequence=0))
for leg in legs:
 for a,b in zip(leg['control_q_rad'][:-1],leg['control_q_rad'][1:]):
  a=np.array(a);b=np.array(b);n=max(2,int(np.ceil(np.max(abs(b-a))/.025))+1)
  for f in np.linspace(0,1,n)[1:]:
   q=a+(b-a)*f;ok,info=robot.check(q);assert ok,info
   dense.append(dict(q_rad=q.tolist(),camera_position_m=robot.camera_pose()[:3,3].tolist(),capture_sequence=None))
 dense[-1]['capture_sequence']=leg['to_sequence'];capture_indices.append(len(dense)-1)
patches=raw['patches'];coverage={}
seen=[set() for _ in patches];counts=np.zeros(len(patches),int)
for v in captures:
 for i,b in zip(v['visible_patches'],v['direction_bins']):seen[i].add(b);counts[i]+=1
for region in sorted(set(p['region'] for p in patches)):
 ids=[i for i,p in enumerate(patches) if p['region']==region]
 req=cfg['selection']['focus_direction_bins'] if region=='operation_area' else cfg['selection']['secondary_direction_bins']
 coverage[region]=dict(proxy_samples=len(ids),samples_seen=int(sum(counts[i]>0 for i in ids)),coverage_fraction=float(np.mean(counts[ids]>0)),samples_seen_from_3_direction_bins=sum(len(seen[i])>=3 for i in ids),samples_meeting_direction_goal=sum(len(seen[i])>=req for i in ids),direction_goal=req,unseen_patch_indices=[i for i in ids if counts[i]==0],capture_views_aimed_at_region=sum(v['region']==region for v in captures),capture_views_containing_region=sum(any(patches[i]['region']==region for i in v['visible_patches']) for v in captures))
points=np.array([p['camera_position_m'] for p in dense]);length=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())
table_z=json.loads((ROOT/'inputs/scene_background.json').read_text())['frame']['table_surface_z_m']
summary=dict(status='offline_connected_background_preview',candidate_view_groups=len(raw['accepted'])+len(raw['rejected']),feasible_view_groups=len(raw['accepted']),selected_before_connection=len(selected),planned_capture_views=len(captures),unconnected=len(unconnected),path_configuration_samples=len(dense),camera_path_length_m=length,connections=dict(collections.Counter(l['method'] for l in legs)),camera_height_above_table_m=[float(points[:,2].min()-table_z),float(points[:,2].max()-table_z)],capture_camera_height_above_table_m=[float(min(v['T_base_camera'][2][3]-table_z for v in captures)),float(max(v['T_base_camera'][2][3]-table_z for v in captures))],capture_priority_counts=dict(collections.Counter(v['region'] for v in captures)),elapsed_s=time.time()-t0)
result=dict(schema_version='test3.background_scan.v1',summary=summary,config=cfg,handeye_source=json.loads((ROOT/'inputs/handeye.json').read_text()),captures=captures,legs=legs,path_dense=dense,capture_dense_indices=capture_indices,unconnected_views=unconnected,replaced_proposals=replaced_proposals,replacement_views=replacement_views,coverage=coverage,patches=patches,patch_view_counts=counts.tolist(),patch_direction_bin_counts=[len(x) for x in seen],hardware_execution=False,live_start_connection='not planned; no measured live start supplied',scene_stage='six task objects removed; static fixtures remain',joint_convention='native USD joint coordinates; real controller mapping not validated',collision_scope='nominal coarse geometry with <=0.025 rad sampled edges, not swept-volume or uncertainty certification',coverage_scope='proxy patches on observed/modelled surfaces; peripheral black drape/covered-object directions are not counted as measured 3D surfaces',global_optimum_claimed=False)
assert len(captures)==cfg['selection']['target_capture_views'],('connected capture count',len(captures))
(out/'camera_scan_plan.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
(out/'coverage_report.json').write_text(json.dumps(dict(summary=summary,regions=coverage,unconnected=unconnected),ensure_ascii=False,indent=2))
(out/'route_progress.json').write_text(json.dumps(dict(stage='route_complete',**summary)))
print('BACKGROUND_ROUTE_DONE',summary,flush=True)
