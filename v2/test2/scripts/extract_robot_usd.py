from pathlib import Path
import sys,json,hashlib
import numpy as np
import argparse
parser=argparse.ArgumentParser(description='Extract the supplied robot USD into offline planning inputs; no hardware access.')
parser.add_argument('--source',type=Path,required=True,help='Robot USD/USDA with referenced assets available')
parser.add_argument('--workspace',type=Path,default=Path(__file__).resolve().parents[1])
parser.add_argument('--usd-python-path',type=Path,help='Optional pxr Python module path from the USD/Isaac installation')
args=parser.parse_args()
if args.usd_python_path:sys.path.insert(0,str(args.usd_python_path))
from pxr import Usd,UsdGeom,UsdPhysics
root=args.workspace.resolve();(root/'inputs').mkdir(parents=True,exist_ok=True)
source=args.source.resolve()
if not source.is_file():parser.error('Robot USD source does not exist')
stage=Usd.Stage.Open(str(source));cache=UsdGeom.XformCache();prims=list(Usd.PrimRange(stage.GetPseudoRoot(),Usd.TraverseInstanceProxies()))
def mat(p):return np.array(cache.GetLocalToWorldTransform(p),dtype=float).T
def qt(q):
 w=float(q.GetReal());x,y,z=map(float,q.GetImaginary())
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def pose(pos,rot):
 t=np.eye(4);t[:3,3]=np.array(pos);t[:3,:3]=qt(rot);return t
bodies={p.GetName():p for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI)}
base=bodies['base_link'];baseinv=np.linalg.inv(mat(base))
record=dict(source=str(source),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),units_m=float(UsdGeom.GetStageMetersPerUnit(stage)),bodies={},joints=[],meshes=[],frozen_gripper='USD authored rest geometry; not live readback')
for n,p in bodies.items():record['bodies'][n]={'path':str(p.GetPath()),'T_base_rest':(baseinv@mat(p)).tolist()}
arm_names=['shoulder_pan_joint','shoulder_lift_joint','elbow_joint','wrist_1_joint','wrist_2_joint','wrist_3_joint']
for p in prims:
 if p.GetName() not in arm_names or not p.IsA(UsdPhysics.RevoluteJoint):continue
 j=UsdPhysics.RevoluteJoint(p)
 record['joints'].append(dict(name=p.GetName(),parent=j.GetBody0Rel().GetTargets()[0].name,child=j.GetBody1Rel().GetTargets()[0].name,axis=j.GetAxisAttr().Get(),range_deg=[float(j.GetLowerLimitAttr().Get()),float(j.GetUpperLimitAttr().Get())],T_parent_joint=pose(j.GetLocalPos0Attr().Get(),j.GetLocalRot0Attr().Get()).tolist(),T_child_joint=pose(j.GetLocalPos1Attr().Get(),j.GetLocalRot1Attr().Get()).tolist()))
record['joints'].sort(key=lambda j:arm_names.index(j['name']))
record['all_joints']=[]
for p in prims:
 if not p.IsA(UsdPhysics.Joint):continue
 j=UsdPhysics.Joint(p);a=j.GetBody0Rel().GetTargets();b=j.GetBody1Rel().GetTargets()
 if not a or not b:continue
 record['all_joints'].append(dict(name=p.GetName(),parent=a[0].name,child=b[0].name,type=p.GetTypeName(),T_parent_joint=pose(j.GetLocalPos0Attr().Get(),j.GetLocalRot0Attr().Get()).tolist(),T_child_joint=pose(j.GetLocalPos1Attr().Get(),j.GetLocalRot1Attr().Get()).tolist()))

arrays={}
for p in prims:
 if not p.IsA(UsdGeom.Mesh):continue
 owner=p.GetParent()
 while owner and owner.GetName() not in bodies:owner=owner.GetParent()
 if not owner:continue
 mesh=UsdGeom.Mesh(p);v=np.array(mesh.GetPointsAttr().Get(),float)
 rel=np.linalg.inv(mat(owner))@mat(p)
 local=v@rel[:3,:3].T+rel[:3,3]
 key='mesh_'+str(len(arrays));arrays[key]=local
 enabled=p.GetAttribute('physics:collisionEnabled').Get()
 record['meshes'].append(dict(key=key,name=str(p.GetPath()),body=owner.GetName(),vertices=len(v),collision_enabled=enabled,local_bounds=[local.min(0).tolist(),local.max(0).tolist()]))
(root/'inputs/robot_kinematics.json').write_text(json.dumps(record,indent=2))
np.savez_compressed(root/'inputs/robot_meshes.npz',**arrays)
print('EXTRACTED',len(record['joints']),'arm joints',len(arrays),'meshes','units',record['units_m'])
for j in record['joints']:print('ARM',j['name'],j['parent'],j['child'],j['range_deg'])
for m in record['meshes']:print('MESH',m['body'],m['vertices'],m['collision_enabled'])
