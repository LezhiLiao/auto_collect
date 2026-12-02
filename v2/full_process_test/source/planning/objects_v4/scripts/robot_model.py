from pathlib import Path
import json,math,itertools,yaml
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import xml.etree.ElementTree as ET
import mujoco
ROOT=Path(__file__).resolve().parents[1]
def fmt(a):return ' '.join(f'{float(x):.10g}' for x in np.asarray(a).ravel())
def quat(R):return Rotation.from_matrix(R).as_quat()[[3,0,1,2]]
def body_at(parent,name,T):
 return ET.SubElement(parent,'body',name=name,pos=fmt(T[:3,3]),quat=fmt(quat(T[:3,:3])))
def build():
 k=json.loads((ROOT/'inputs/robot_kinematics.json').read_text())
 arrays=np.load(ROOT/'inputs/robot_meshes.npz')
 raise RuntimeError('Use the frozen registered robot_scene.xml; do not silently rebuild from historical geometry')
 h=json.loads((ROOT/'inputs/handeye.json').read_text())
 xml=ET.Element('mujoco',model='test2_ur5e_offline')
 ET.SubElement(xml,'compiler',angle='radian',inertiafromgeom='true',autolimits='true')
 ET.SubElement(xml,'option',gravity='0 0 0',timestep='.01',iterations='20')
 default=ET.SubElement(xml,'default');ET.SubElement(default,'geom',margin='.015',gap='0',density='900',friction='.7 .01 .001')
 ET.SubElement(default,'joint',damping='1')
 asset=ET.SubElement(xml,'asset');world=ET.SubElement(xml,'worldbody')
 bodies={'base_link':ET.SubElement(world,'body',name='base_link')}
 names=['base_link']+[j['child'] for j in k['joints']]
 for j in k['joints']:
  anchor=body_at(bodies[j['parent']],j['name']+'_anchor',np.array(j['T_parent_joint']))
  ax=np.eye(3)['XYZ'.index(j['axis'])]
  ET.SubElement(anchor,'joint',name=j['name'],type='hinge',axis=fmt(ax),range=fmt(np.radians(j['range_deg'])))
  bodies[j['child']]=body_at(anchor,j['child'],np.linalg.inv(np.array(j['T_child_joint'])))
 tool_frames={'wrist_3_link':np.eye(4)}
 pending=[j for j in k['all_joints'] if j['name'] not in [a['name'] for a in k['joints']] and 'inner_finger_knuckle_joint' not in j['name']]
 for _ in range(12):
  for j in pending:
   if j['parent'] in tool_frames and j['child'] not in tool_frames:
    tool_frames[j['child']]=tool_frames[j['parent']]@np.array(j['T_parent_joint'])@np.linalg.inv(j['T_child_joint'])
 for name in sorted({m['body'] for m in k['meshes']}-set(names)):
  assert name in tool_frames,name
  bodies[name]=body_at(bodies['wrist_3_link'],name,tool_frames[name])
 meshes=[]
 for name in bodies:
  ms=[m for m in k['meshes'] if m['body']==name]
  coll=[m for m in ms if '/collisions/' in m['name'] or m['collision_enabled'] is True]
  if coll:ms=coll
  for index,m in enumerate(ms):
   v=np.unique(np.round(arrays[m['key']],7),axis=0)
   hull=ConvexHull(v);v=v[hull.vertices]
   meshname='mesh_'+name+'_'+str(index)
   ET.SubElement(asset,'mesh',name=meshname,vertex=fmt(v))
   ET.SubElement(bodies[name],'geom',name='robot_'+name+'_'+str(index),type='mesh',mesh=meshname,rgba='.55 .61 .66 1')
   meshes.append(dict(body=name,source_mesh=m['name'],hull_vertices=len(v)))
 hand=np.array(h['T_parent_camera']);cam=body_at(bodies['wrist_3_link'],'camera_optical',hand)
 ET.SubElement(cam,'site',name='camera_optical',pos='0 0 0',size='.003')
 # Original D415/tool envelope retained from USD; do not replace with guessed camera dimensions.
 env=[]
 for o in scene['regions']:
  if o['role'] not in ['object_candidate','support','keepout','reference']:continue
  if o['id']=='board':continue # thin plate already on table; preserve separately for scene viewing
  q=Rotation.from_euler('z',o.get('yaw_deg',0),degrees=True).as_quat()[[3,0,1,2]]
  attrs=dict(name='env_'+o['id'],type='box',pos=fmt(o['center_m']),size=fmt(np.array(o['size_m'])/2),quat=fmt(q),rgba='.5 .55 .6 1')
  # Separate fixed body makes intentional base/support exclusions explicit.
  b=ET.SubElement(world,'body',name='envbody_'+o['id'])
  ET.SubElement(b,'geom',**attrs);env.append(o['id'])
 contact=ET.SubElement(xml,'contact')
 for a,b in zip(names[:-1],names[1:]):ET.SubElement(contact,'exclude',body1=a,body2=b)
 ET.SubElement(contact,'exclude',body1='base_link',body2='envbody_robot_bench')
 ET.indent(xml)
 (ROOT/'inputs/robot_scene.xml').write_text(ET.tostring(xml,encoding='unicode'))
 (ROOT/'inputs/model_provenance.json').write_text(json.dumps(dict(geometry_source=k['source'],geometry='convex hull per collision mesh; no merged hull across camera mount and palm',camera_housing='original d415_and_cable collision mesh retained conservatively; inseparable short cable extension remains in this tool proxy',gripper='zero-angle open assembly reconstructed from USD joint constraints; not authored display transforms or live state',environment='test1 coarse boxes',cables='global cable_unknown excluded per operator assurance; original combined D415/tool collision envelope retained',meshes=meshes,environment_ids=env),indent=2))
 return ROOT/'inputs/robot_scene.xml'
class Robot:
 def __init__(self):
  p=ROOT/'inputs/robot_scene.xml'
  if not p.exists():build()
  self.m=mujoco.MjModel.from_xml_path(str(p));self.d=mujoco.MjData(self.m)
  self.m.opt.enableflags|=int(mujoco.mjtEnableBit.mjENBL_NATIVECCD)
  self.m.opt.ccd_iterations=200;self.m.opt.ccd_tolerance=1e-8;self.m.geom_margin[:]=.060
  self.wrist=mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_BODY,'wrist_3_link')
  self.camera=mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_BODY,'camera_optical')
  self.hand=np.array(json.loads((ROOT/'inputs/handeye.json').read_text())['T_parent_camera'])
  self.limits=self.m.jnt_range.copy();self.jp=np.zeros((3,self.m.nv));self.jr=np.zeros_like(self.jp)
  self.clearance=.008
  self.environment_clearance=float(yaml.safe_load((ROOT.parents[1]/"config.yaml").read_text())["clearance_mm"])/1000
  self.factory=json.loads((ROOT/'inputs/controller_kinematics.json').read_text())['kinematics_info']
 def set(self,q,collision=False):
  self.d.qpos[:]=q
  mujoco.mj_kinematics(self.m,self.d);mujoco.mj_comPos(self.m,self.d)
  if collision:mujoco.mj_collision(self.m,self.d)
 def wrist_pose(self):
  q=self.d.qpos;T=np.eye(4);k=self.factory
  for i in range(6):
   th=q[i]+k['DHtheta'][i];a=k['DHa'][i];di=k['DHd'][i];al=k['DHalpha'][i];c,s=np.cos(th),np.sin(th);ca,sa=np.cos(al),np.sin(al)
   T=T@np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,di],[0,0,0,1]])
  return T
 def camera_pose(self):
  return self.wrist_pose()@self.hand
 def check(self,q,detail=False):
  if np.any(q<self.limits[:,0]+.001) or np.any(q>self.limits[:,1]-.001):return False,{'reason':'joint_limit'}
  self.set(q,True);minimum=1.
  for c in self.d.contact[:self.d.ncon]:
   minimum=min(minimum,float(c.dist))
   names=[mujoco.mj_id2name(self.m,mujoco.mjtObj.mjOBJ_GEOM,int(i)) for i in c.geom]
   threshold=self.environment_clearance if any(n.startswith('env_') for n in names) else self.clearance
   if c.dist<threshold:
    return False,{'reason':'collision_or_clearance','pair':[mujoco.mj_id2name(self.m,mujoco.mjtObj.mjOBJ_GEOM,int(i)) for i in c.geom],'distance_m':float(c.dist)}
  return True,{'reason':'model_pass','near_contact_minimum_m':None if minimum==1. else minimum,'threshold_m':self.clearance}
 def ik(self,target_camera,seed,maxiter=90):
  target=target_camera@np.linalg.inv(self.hand)
  q=np.array(seed,float).copy()
  for iteration in range(maxiter):
   self.set(q);cur=self.wrist_pose()
   ep=target[:3,3]-cur[:3,3]
   er=Rotation.from_matrix(target[:3,:3]@cur[:3,:3].T).as_rotvec()
   if np.linalg.norm(ep)<.0012 and np.linalg.norm(er)<.009:
    return q,dict(position_error_m=float(np.linalg.norm(ep)),angle_error_rad=float(np.linalg.norm(er)),iterations=iteration)
   mujoco.mj_jacBody(self.m,self.d,self.jp,self.jr,self.wrist)
   J=np.vstack((self.jp,self.jr*.22));e=np.r_[ep,er*.22]
   damp=.006
   dq=J.T@np.linalg.solve(J@J.T+damp*damp*np.eye(6),e)
   dq=np.clip(dq,-.16,.16)
   q=np.clip(q+dq,self.limits[:,0]+.002,self.limits[:,1]-.002)
  return None,dict(reason='ik_not_converged',position_error_m=float(np.linalg.norm(ep)),angle_error_rad=float(np.linalg.norm(er)))
 def edge(self,a,b,step=.01):
  n=max(2,int(np.ceil(np.max(abs(np.array(b)-a))/step))+1)
  for f in np.linspace(0,1,n):
   q=np.array(a)+(np.array(b)-a)*f
   ok,info=self.check(q)
   if not ok:return False,dict(fraction=float(f),**info)
  return True,dict(samples=n)
if __name__=='__main__':
 path=build();robot=Robot();print('MODEL',robot.m.nq,robot.m.nbody,robot.m.ngeom)
 k=json.loads((ROOT/'inputs/robot_kinematics.json').read_text())
 T=np.eye(4)
 for j in k['joints']:T=T@np.array(j['T_parent_joint'])@np.linalg.inv(j['T_child_joint'])
 robot.set(np.zeros(6));assert np.allclose(robot.wrist_pose(),T,atol=1e-6)
 print('ZERO_FK',np.round(T,4).tolist())
 q=np.array([1.4,-1.8,1.9,-1.7,-1.55,0.]);robot.set(q)
 target=robot.camera_pose();qi,info=robot.ik(target,q+.05);assert qi is not None
 robot.set(qi);assert np.linalg.norm(robot.camera_pose()[:3,3]-target[:3,3])<.002
 print('HAND_EYE_IK_ROUNDTRIP',info,'SEED_CHECK',robot.check(q),'CAMERA_AT_SEED',target[:3,3].tolist())
