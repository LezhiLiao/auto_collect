from pathlib import Path
import json,sys,numpy as np,mujoco,time
ROOT=Path('/data/user/TwinAligner/project/auto_collect/v2/full_process_test')
sys.path.insert(0,str(ROOT/'planning/objects_v2/scripts'))
from robot_model import Robot
robot=Robot()
names=[mujoco.mj_id2name(robot.m,mujoco.mjtObj.mjOBJ_GEOM,i) for i in range(robot.m.ngeom)]
bodies=[mujoco.mj_id2name(robot.m,mujoco.mjtObj.mjOBJ_BODY,int(i)) for i in robot.m.geom_bodyid]
def inspect(label,poses):
 pairs={};t0=time.monotonic()
 for idx,q in enumerate(poses):
  robot.set(q,True)
  seen={}
  for c in robot.d.contact[:robot.d.ncon]:
   a,b=map(int,c.geom)
   if names[a].startswith('env_') or names[b].startswith('env_'):continue
   key=' | '.join(sorted([bodies[a],bodies[b]]))
   if key not in seen or c.dist<seen[key]['distance_m']:seen[key]={'distance_m':float(c.dist),'geoms':[names[a],names[b]]}
  for key,v in seen.items():
   d=v['distance_m']
   p=pairs.setdefault(key,{'min_m':d,'max_detected_m':d,'samples':0,'below30mm':0,'below50mm':0,'minimum_sample':idx,'q_at_min_rad':np.array(q).tolist(),'geom_at_min':v['geoms']})
   p['samples']+=1;p['max_detected_m']=max(p['max_detected_m'],d);p['below30mm']+=int(d<.03);p['below50mm']+=int(d<.05)
   if d<p['min_m']:p.update(min_m=d,minimum_sample=idx,q_at_min_rad=np.array(q).tolist(),geom_at_min=v['geoms'])
 out={'phase':label,'sample_count':len(poses),'elapsed_s':time.monotonic()-t0,'pairs':dict(sorted(pairs.items(),key=lambda p:p[1]['min_m']))}
 (ROOT/'reports'/('self_clearance_'+label+'.json')).write_text(json.dumps(out,indent=2))
 print(label,len(poses),[(k,round(v['min_m']*1000,2),round(v['max_detected_m']*1000,2),v['below50mm']) for k,v in out['pairs'].items()],flush=True)
p=json.loads((ROOT/'planning/objects_v2/outputs/execution_plan.json').read_text())
w=p['execution_waypoints'];poses=[w[291]['q_rad']]
for a,b in zip(w[291:-1],w[292:]):
 qa=np.array(a['q_rad']);qb=np.array(b['q_rad']);n=max(2,int(np.ceil(np.max(abs(qb-qa))/.005))+1);poses.extend(np.linspace(qa,qb,n)[1:])
inspect('object_remaining_278',poses)
# Background frozen scene differs; the robot self geometry is identical.
p=json.loads((ROOT/'planning/background/outputs/camera_scan_plan.json').read_text())
inspect('background_500',[x['q_rad'] for x in p['path_dense']])
