from pathlib import Path
import json,time,copy,collections
import numpy as np
from safe_robot_model import Robot,ROOT
out=ROOT/'outputs';plan_file=out/'camera_scan_plan.json';p=json.loads(plan_file.read_text())
r=Robot();cap=p['captures'];legs=p['legs'];t0=time.time();original=copy.deepcopy(p)
indices=p['capture_dense_indices'];coords=np.array([x['camera_position_m'] for x in p['path_dense']])
def motion_time(a,b):
 delta=abs(np.array(b)-a);n=max(1,int(np.ceil(max(delta.max()/np.radians(25),delta[5]/np.radians(20)))));d=float(delta.max())/n;v=2/3;acc=1.4*2/3;return n*(2*np.sqrt(d/acc) if d<v*v/acc else d/v+v/acc)
costs=[sum(motion_time(a,b) for a,b in zip(l['control_q_rad'][:-1],l['control_q_rad'][1:])) for l in legs]
cache={};calls=0
def line(a,b):
 global calls
 key=(tuple(np.round(a,7)),tuple(np.round(b,7)))
 if key in cache:return cache[key]
 calls+=1
 a=np.array(a);b=np.array(b);n=max(2,int(np.ceil(np.max(abs(b-a))/.005))+1)
 points=[]
 for f in np.linspace(0,1,n):
  q=a+f*(b-a);ok,info=r.check(q)
  if not ok:cache[key]=None;return None
  points.append(r.camera_pose()[:3,3].copy())
 cost=motion_time(a,b)
 result=(cost,dict(method='checked_2opt',control_q_rad=[a.tolist(),b.tolist()]))
 cache[key]=result
 return result
improvements=0;passes=0
while passes<4 and calls<800:
 passes+=1;changed=0;n=len(cap)
 for i in sorted(range(n-2),key=lambda i:-costs[i]):
  if calls>=800:break
  qa=np.array(cap[i]['q_rad']);qb=np.array(cap[i+1]['q_rad'])
  pairs=[]
  for j in range(i+2,n-1):
   qc=np.array(cap[j]['q_rad']);qd=np.array(cap[j+1]['q_rad'])
   bound=(np.max(abs(qc-qa))+np.max(abs(qd-qb)))/(2/3)
   if bound>=costs[i]+costs[j]-.03:continue
   proxy=np.linalg.norm(qc-qa)+np.linalg.norm(qd-qb)
   pairs.append((proxy,j))
  for _,j in sorted(pairs)[:12]:
   a=line(cap[i]['q_rad'],cap[j]['q_rad'])
   if a is None or a[0]>=costs[i]+costs[j]-.03:continue
   b=line(cap[i+1]['q_rad'],cap[j+1]['q_rad'])
   if b is None or a[0]+b[0]>=costs[i]+costs[j]-.03:continue
   old=costs[i]+costs[j]
   cap=cap[:i+1]+cap[i+1:j+1][::-1]+cap[j+1:]
   middle=[dict(l,control_q_rad=l['control_q_rad'][::-1]) for l in legs[i+1:j][::-1]]
   legs=legs[:i]+[a[1]]+middle+[b[1]]+legs[j+1:]
   costs=costs[:i]+[a[0]]+costs[i+1:j][::-1]+[b[0]]+costs[j+1:]
   assert len(legs)==len(cap)-1==len(costs)
   changed+=1;improvements+=1
   break
 if changed==0:break
 print(dict(pass_number=passes,improvements=improvements,estimated_motion_s=sum(costs),checked_lines=calls),flush=True)
assert sorted(v['id'] for v in cap)==sorted(v['id'] for v in original['captures'])
for i,v in enumerate(cap):v['sequence']=i
dense=[dict(q_rad=cap[0]['q_rad'],camera_position_m=np.array(cap[0]['T_base_camera'])[:3,3].tolist(),capture_sequence=0)];capture_indices=[0]
for i,leg in enumerate(legs):
 leg['from_sequence']=i;leg['to_sequence']=i+1
 assert np.max(abs(np.array(leg['control_q_rad'][0])-cap[i]['q_rad']))<1e-7
 assert np.max(abs(np.array(leg['control_q_rad'][-1])-cap[i+1]['q_rad']))<1e-7
 for a,b in zip(leg['control_q_rad'][:-1],leg['control_q_rad'][1:]):
  a=np.array(a);b=np.array(b);n=max(2,int(np.ceil(np.max(abs(b-a))/.005))+1)
  for f in np.linspace(0,1,n)[1:]:
   q=a+f*(b-a);ok,info=r.check(q);assert ok,info
   dense.append(dict(q_rad=q.tolist(),camera_position_m=r.camera_pose()[:3,3].tolist(),capture_sequence=None))
 dense[-1]['capture_sequence']=i+1;capture_indices.append(len(dense)-1)
points=np.array([v['camera_position_m'] for v in dense]);length=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())
table_z=json.loads((ROOT/'../../scene/scene_boxes.json').read_text())['frame']['table_surface_z_m']
p.update(captures=cap,legs=legs,path_dense=dense,capture_dense_indices=capture_indices)
s=p['summary'];before=s['camera_path_length_m']
s.update(path_configuration_samples=len(dense),camera_path_length_m=length,connections=dict(collections.Counter(l['method'] for l in legs)),camera_height_above_table_m=[float(points[:,2].min()-table_z),float(points[:,2].max()-table_z)])
p['route_optimization']=dict(method='bounded motion-time 2-opt; configured bounded joint speed and acceleration; all replacement edges checked',passes=passes,improvements=improvements,checked_lines=calls,path_before_m=before,path_after_m=length,elapsed_s=time.time()-t0,global_optimum_claimed=False)
(out/'diagnostics').mkdir(exist_ok=True)
(out/'diagnostics/pre_route_optimization.json').write_text(json.dumps(original,ensure_ascii=False))
plan_file.write_text(json.dumps(p,ensure_ascii=False,indent=2))
report=json.loads((out/'coverage_report.json').read_text());report['summary']=s;(out/'coverage_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
(out/'route_progress.json').write_text(json.dumps(dict(stage='route_optimized',**s)))
print('OPTIMIZED',json.dumps(p['route_optimization']),flush=True)
