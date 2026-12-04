"""Optional CAD adapter: URDF FK/Jacobian/IK + MuJoCo native convex distance checks.
No robot SDK, camera SDK, network calls, or control commands are imported here.
"""
from pathlib import Path
import hashlib, xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from .config import digest
from .joint_limits import controller_bounds

def transform(origin):
    T=np.eye(4)
    if origin is not None:
        T[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
        T[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
    return T

class UrdfAdapter:
    def __init__(self,cfg):
        import mujoco, trimesh
        self.mj=mujoco;self.tm=trimesh;self.cfg=cfg;r=cfg['robot'];self.directory=Path(r['urdf_dir']);file=Path(r['urdf_file']);self.path=file if file.is_absolute() else self.directory/file;self.tree=ET.parse(self.path).getroot();self.files={str(self.path):hashlib.sha256(self.path.read_bytes()).hexdigest()}
        self.joints=[];children=set()
        for e in self.tree.findall('joint'):
            axis=np.fromstring(e.find('axis').get('xyz','1 0 0') if e.find('axis') is not None else '1 0 0',sep=' ');axis=axis/np.linalg.norm(axis)
            j={'name':e.get('name'),'type':e.get('type'),'parent':e.find('parent').get('link'),'child':e.find('child').get('link'),'origin':transform(e.find('origin')),'axis':axis,'element':e};self.joints.append(j);children.add(j['child'])
        self.base=r.get('base_link') or next(e.get('name') for e in self.tree.findall('link') if e.get('name') not in children)
        self.flange=r['flange_link'];self.names=r['active_joints'];self.lower=[];self.upper=[]
        for name in self.names:
            j=next(j for j in self.joints if j['name']==name);limit=j['element'].find('limit')
            if limit is None or j['type']=='continuous':raise ValueError('Explicit bounded joint limits required, including cable/wrist budget')
            self.lower.append(float(limit.get('lower'))+.02);self.upper.append(float(limit.get('upper'))-.02)
        self.lower=np.array(self.lower);self.upper=np.array(self.upper);self.initial_q=np.array(r['initial_q'],dtype=float)
        self.lower,self.upper=controller_bounds(cfg,self.lower,self.upper)
        self.X=np.array(r['T_flange_camera'],dtype=float);self.components=[]
        for link in self.tree.findall('link'):
            for i,e in enumerate(link.findall('collision')):
                geom=e.find('geometry');mesh=geom.find('mesh');box=geom.find('box');sphere=geom.find('sphere');cyl=geom.find('cylinder')
                if mesh is not None:
                    name=mesh.get('filename')
                    if name.startswith('package://'):
                        package,relative=name[len('package://'):].split('/',1);root=Path(r.get('mesh_packages',{}).get(package,self.directory/package));path=root/relative
                    else:path=self.directory/name
                    if not path.is_file():raise FileNotFoundError(f'URDF mesh missing: {path}; configure mesh_packages explicitly')
                    m=trimesh.load(path,force='mesh');m.apply_scale(np.fromstring(mesh.get('scale','1 1 1'),sep=' '));self.files[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
                elif box is not None:m=trimesh.creation.box(extents=np.fromstring(box.get('size'),sep=' '))
                elif sphere is not None:m=trimesh.creation.icosphere(subdivisions=1,radius=float(sphere.get('radius')))
                elif cyl is not None:m=trimesh.creation.cylinder(radius=float(cyl.get('radius')),height=float(cyl.get('length')),sections=24)
                else:raise ValueError('Unsupported URDF collision shape')
                m.apply_transform(transform(e.find('origin')));self.components.append({'id':f'{link.get("name")}:{i}','link':link.get('name'),'vertices':np.asarray(m.convex_hull.vertices)})
        for component in r.get('tool_components',[]):
            if 'vertices' in component:v=np.array(component['vertices'])
            else:
                m=trimesh.creation.box(extents=component['size_m']);T=np.array(component.get('T_link_component',np.eye(4)));m.apply_transform(T);v=np.asarray(m.vertices)
            self.components.append(dict(component,vertices=v))
        if not self.components:raise ValueError('URDF has no collision geometry')
        self.gripper_links=set(r['gripper_links']);reference=self.transforms(self.initial_q);F=np.linalg.inv(reference[self.flange]);points=[]
        for c in self.components:
            if c['link'] in self.gripper_links:
                T=F@reference[c['link']];points.extend(c['vertices']@T[:3,:3].T+T[:3,3])
        if not points:raise ValueError('No separate gripper collision components found')
        self.gripper=np.array(points);self.ignored=set();self.assembly={}
        # Fixed connected links are one rigid component; moving adjacency is excluded by URDF relation.
        links={e.get('name'):e.get('name') for e in self.tree.findall('link')}
        def root(k):
            while links[k]!=k:k=links[k]
            return k
        for j in self.joints:
            if j['type']=='fixed':links[root(j['child'])]=root(j['parent'])
        adjacency={frozenset((j['parent'],j['child'])) for j in self.joints}
        srdf=r.get('srdf_file')
        if srdf:
            path=Path(srdf);path=path if path.is_absolute() else self.directory/path;self.files[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
            adjacency.update(frozenset((e.get('link1'),e.get('link2'))) for e in ET.parse(path).getroot().findall('disable_collisions') if e.get('reason') in ('Adjacent','Never'))
        self.pairs=[]
        for i,a in enumerate(self.components):
            for j,b in enumerate(self.components[:i]):
                pair=frozenset((a['link'],b['link']))
                if root(a['link'])==root(b['link']) or pair in adjacency:continue
                self.pairs.append((i,j))
        for row in r.get('assembly_clearances',[]):self.assembly[frozenset(row['links'])]=float(row['min_m'])
        assets=''.join(f'<mesh name="m{i}" vertex="'+ ' '.join(map(str,c['vertices'].ravel()))+'"/>' for i,c in enumerate(self.components));bodies=''.join(f'<body mocap="true"><geom type="mesh" mesh="m{i}"/></body>' for i in range(len(self.components)))
        self.model=mujoco.MjModel.from_xml_string('<mujoco><option><flag nativeccd="enable"/></option><asset>'+assets+'</asset><worldbody>'+bodies+'</worldbody></mujoco>');self.model.opt.ccd_iterations=200;self.data=mujoco.MjData(self.model)
        evidence=r.get('model_evidence',{});self.geometry_verified=bool(evidence.get('controller_fk_verified') and evidence.get('gripper_verified') and evidence.get('camera_mount_verified'))
    def identity(self):return {'kind':'urdf_native_gjk','files':self.files,'config':self.cfg['robot']}
    def transforms(self,q):
        values=dict(self.cfg['robot'].get('fixed_joint_positions',{}));values.update(zip(self.names,q));poses={self.base:np.eye(4)};remaining=list(self.joints)
        while remaining:
            changed=False
            for j in list(remaining):
                if j['parent'] not in poses:continue
                T=np.eye(4);x=values.get(j['name'],0.)
                if j['type'] in ['revolute','continuous']:T[:3,:3]=Rotation.from_rotvec(j['axis']*x).as_matrix()
                elif j['type']=='prismatic':T[:3,3]=j['axis']*x
                poses[j['child']]=poses[j['parent']]@j['origin']@T;remaining.remove(j);changed=True
            if not changed:raise ValueError('Disconnected or cyclic URDF graph')
        return poses
    def fk(self,q):return self.transforms(q)[self.flange]@self.X
    def jacobian(self,q):
        poses=self.transforms(q);end=(poses[self.flange]@self.X)[:3,3];cols=[]
        for name in self.names:
            j=next(j for j in self.joints if j['name']==name);T=poses[j['parent']]@j['origin'];axis=T[:3,:3]@j['axis']
            cols.append(np.r_[axis,np.zeros(3)] if j['type']=='prismatic' else np.r_[np.cross(axis,end-T[:3,3]),axis])
        return np.array(cols).T
    def sigma(self,q):
        J=self.jacobian(q);J[:3]/=.4;return float(np.linalg.svd(J,compute_uv=False)[-1])
    def ik(self,T,seed,position_tolerance,orientation_tolerance):
        q=np.clip(np.array(seed,dtype=float),self.lower,self.upper)
        for _ in range(55):
            C=self.fk(q);dp=T[:3,3]-C[:3,3];dr=Rotation.from_matrix(T[:3,:3]@C[:3,:3].T).as_rotvec()
            if np.linalg.norm(dp)<=position_tolerance and np.linalg.norm(dr)<=orientation_tolerance:return q
            J=self.jacobian(q);J[:3]/=.4;err=np.r_[dp/.4,dr];dq=J.T@np.linalg.solve(J@J.T+.0004*np.eye(6),err);dq*=min(1.,.15/(max(abs(dq))+1e-12));q=np.clip(q+dq,self.lower,self.upper)
        return None
    def gripper_min_z_at_camera(self,T):
        F=T@np.linalg.inv(self.X);return float((self.gripper@F[:3,:3].T+F[:3,3])[:,2].min())
    def preview(self,q):
        poses=self.transforms(q);boxes=[]
        for c in self.components:
            T=poses[c['link']];v=c['vertices']@T[:3,:3].T+T[:3,3];boxes.append({'id':c['id'],'min_m':v.min(0).tolist(),'max_m':v.max(0).tolist()})
        return {'links':[poses[j['child']][:3,3].tolist() for j in self.joints if j['name'] in self.names],'collision_boxes':boxes}
    def check(self,q,scene,clearance):
        poses=self.transforms(q);vertices=[]
        for i,c in enumerate(self.components):
            T=poses[c['link']];rot=Rotation.from_matrix(T[:3,:3]).as_quat();self.data.mocap_pos[i]=T[:3,3];self.data.mocap_quat[i]=rot[[3,0,1,2]];vertices.append(c['vertices']@T[:3,:3].T+T[:3,3])
        self.mj.mj_forward(self.model,self.data)
        for i,j in self.pairs:
            pair=frozenset((self.components[i]['link'],self.components[j]['link']));limit=self.assembly.get(pair,clearance)
            distance=self.mj.mj_geomDistance(self.model,self.data,i,j,max(.1,limit+.01),None)
            if distance<limit:return False,f'self:{self.components[i]["id"]}/{self.components[j]["id"]}'
        # Conservative per-component checks, never merge gripper/camera into one giant envelope.
        for c,v in zip(self.components,vertices):
            if c['link']==self.base:continue
            lo=v.min(0);hi=v.max(0)
            if lo[2]<scene['table']['z_m']+clearance:return False,f'table:{c["id"]}'
            obstacles=list(scene.get('keepouts',[]))
            if scene.get('phase')!='background':
                for ob in scene['objects']:
                    center=np.array(ob['center_m']);half=np.array(ob['size_m'])/2;obstacles.append({'id':ob['id'],'min_m':(center-half).tolist(),'max_m':(center+half).tolist()})
            for ob in obstacles:
                d=np.maximum(np.maximum(np.array(ob['min_m'])-hi,lo-np.array(ob['max_m'])),0)
                if np.linalg.norm(d)<clearance:return False,f'environment:{ob["id"]}/{c["id"]}'
        return True,'native_gjk_and_component_environment'

def create(cfg):return UrdfAdapter(cfg)
