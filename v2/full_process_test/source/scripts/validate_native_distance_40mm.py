from pathlib import Path
import json,sys,numpy as np,mujoco,hashlib,time
from scipy.spatial import ConvexHull
from scipy.optimize import minimize,LinearConstraint
R=Path('/data/user/TwinAligner/project/auto_collect/v2/full_process_test')
sys.path.insert(0,str(R/'planning/objects_v4/scripts'))
from safe_robot_model import Robot,POLICY
robot=Robot();p=R/'planning/objects_v4/outputs/execution_plan.json';plan=json.loads(p.read_text())
names=[mujoco.mj_id2name(robot.m,mujoco.mjtObj.mjOBJ_GEOM,i) for i in range(robot.m.ngeom)]
bn=[mujoco.mj_id2name(robot.m,mujoco.mjtObj.mjOBJ_BODY,int(b)) for b in robot.m.geom_bodyid]
minimum={'self':None,'environment':None,'joint_assembly':{}}
for ix,row in enumerate(plan['path_dense']):
 q=np.array(row['q_rad']);ok,info=robot.check(q);assert ok,(ix,info)
 for c in robot.d.contact[:robot.d.ncon]:
  a,b=map(int,c.geom);key=' | '.join(sorted([bn[a],bn[b]]));d=float(c.dist)
  value={'distance_m':d,'geoms':[names[a],names[b]],'sample_index':ix,'q_rad':q.tolist()}
  if key in POLICY['near_joint_clearance_m']:
   if key not in minimum['joint_assembly'] or d<minimum['joint_assembly'][key]['distance_m']:minimum['joint_assembly'][key]=value
  else:
   kind='environment' if any(names[g].startswith('env_') for g in [a,b]) else 'self'
   if minimum[kind] is None or d<minimum[kind]['distance_m']:minimum[kind]=value
def world_vertices(g):
 mid=int(robot.m.geom_dataid[g])
 if robot.m.geom_type[g]==mujoco.mjtGeom.mjGEOM_MESH:
  adr=int(robot.m.mesh_vertadr[mid]);n=int(robot.m.mesh_vertnum[mid]);v=robot.m.mesh_vert[adr:adr+n].astype(float)
 elif robot.m.geom_type[g]==mujoco.mjtGeom.mjGEOM_BOX:
  import itertools
  v=np.array(list(itertools.product([-1,1],repeat=3)))*robot.m.geom_size[g]
 else:raise ValueError('Unsupported validation geom')
 return v@robot.d.geom_xmat[g].reshape(3,3).T+robot.d.geom_xpos[g]
cases=[]
for label,row in [('current',{'q_rad':plan['measured_resume_start_q_rad'],'geoms':['robot_upper_arm_link_0','robot_robotiq_base_link_2']}),('minimum_self',minimum['self']),('minimum_environment',minimum['environment'])]:
 if row is None:continue
 robot.set(row['q_rad'],True);g=[names.index(n) for n in row['geoms']]
 v=[world_vertices(i) for i in g];equ=[ConvexHull(x).equations for x in v]
 A=np.zeros((len(equ[0])+len(equ[1]),6));A[:len(equ[0]),:3]=equ[0][:,:3];A[len(equ[0]):,3:]=equ[1][:,:3];upper=-np.r_[equ[0][:,3],equ[1][:,3]]
 def cost(x):d=x[:3]-x[3:];return .5*float(d@d)
 def jac(x):d=x[:3]-x[3:];return np.r_[d,-d]
 opt=minimize(cost,np.r_[v[0].mean(0),v[1].mean(0)],jac=jac,constraints=[LinearConstraint(A,-np.inf,upper)],method='SLSQP',options={'ftol':1e-14,'maxiter':300})
 assert opt.success and np.max(A@opt.x-upper)<1e-7,opt.message
 independent=float(np.linalg.norm(opt.x[:3]-opt.x[3:]));native=[]
 for margin in [.045,.06,.1]:
  robot.m.geom_margin[:]=margin;robot.set(row['q_rad'],True)
  for bound in [.04,.06,.1,.2]:
   endpoints=np.zeros(6);native.append(float(mujoco.mj_geomDistance(robot.m,robot.d,*g,bound,endpoints)))
 error=max(abs(x-independent) for x in native);assert error<2e-5,(label,error)
 cases.append({'label':label,'geoms':row['geoms'],'native_distance_range_m':[min(native),max(native)],'independent_convex_QP_distance_m':independent,'max_difference_m':error,'independent_closest_points':opt.x.reshape(2,3).tolist()})
report={'status':'passed','plan_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'path_samples':len(plan['path_dense']),'required_clearance_mm':40,'minimum_clearances':minimum,'independent_distance_validation':cases,'legacy_issue':'MuJoCo 3.2.5 legacy MPR positive-distance results depend on margin/distmax. Native GJK enabled and cross-checked against convex QP. Earlier legacy distance reports superseded.','source':'https://mujoco.readthedocs.io/en/stable/computation/#geom-distance'}
(R/'reports/native_distance_validation_40mm.json').write_text(json.dumps(report,indent=2))
print(json.dumps({'status':report['status'],'samples':report['path_samples'],'self_min_mm':minimum['self']['distance_m']*1000,'environment_min_mm':None if minimum['environment'] is None else minimum['environment']['distance_m']*1000,'cross_checks':cases}),flush=True)
