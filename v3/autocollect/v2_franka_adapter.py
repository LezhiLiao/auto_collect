"""Bridge an existing validated v2 Franka CAD installation into the pure v3 planner.
Only numerical model modules are loaded, never historical capture/control executors.
"""
import hashlib,importlib,threading,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .joint_limits import controller_bounds
_LOCK=threading.RLock()
class Adapter:
    def __init__(self,cfg):
        root=Path(cfg['robot']['geometry_root']).resolve();sys.path.insert(0,str(root/'scripts'))
        self.model=importlib.import_module('detailed_franka_geometry');self.scene_module=importlib.import_module('detailed_scan_geometry');self.initial_q=np.array(cfg['robot']['initial_q']);self.lower=self.model.LOW.copy();self.upper=self.model.HIGH.copy()
        self.lower,self.upper=controller_bounds(cfg,self.lower,self.upper)
        with _LOCK:self.geometry=self.scene_module.ScanGeometry()
        self.original_scene=dict(self.scene_module.SCENE);self.cfg=cfg
        evidence=cfg['robot'].get('model_evidence',{});self.geometry_verified=all(evidence.get(x) is True for x in ['controller_fk_verified','gripper_verified','camera_mount_verified'])
        assets=[root/'scripts'/n for n in ['franka_geometry.py','scan_geometry.py','detailed_franka_geometry.py','detailed_scan_geometry.py']]+[root/'calibration/handeye_001/handeye_result.json',root/'calibration/handeye_001/robot_reference.json']
        self.hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in assets}
        urdf=Path(self.model.SOURCE)
        for p in urdf.rglob('*'):
            if p.is_file() and p.suffix.lower() in ['.urdf','.srdf','.stl','.glb']:self.hashes[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
    def identity(self):return {'kind':'validated_v2_franka_cad','assets':self.hashes,'initial_q':self.initial_q.tolist(),'effective_lower':self.lower.tolist(),'effective_upper':self.upper.tolist(),'controller_limits':self.cfg['robot'].get('controller_joint_limits'),'tool_components':list(self.geometry.names)}
    def fk(self,q):return self.model.fk(q)[-1]@self.model.X
    def ik(self,T,seed,position_tolerance,orientation_tolerance):
        q=np.clip(np.array(seed,dtype=float),self.lower,self.upper)
        for _ in range(55):
            C,J=self.scene_module.camera_and_jac(q);dp=T[:3,3]-C[:3,3];dr=Rotation.from_matrix(T[:3,:3]@C[:3,:3].T).as_rotvec()
            if np.linalg.norm(dp)<=position_tolerance and np.linalg.norm(dr)<=orientation_tolerance:return q
            J[:3]/=.4;err=np.r_[dp/.4,dr];dq=J.T@np.linalg.solve(J@J.T+.0004*np.eye(6),err);dq*=min(1.,.15/(max(abs(dq))+1e-12));q=np.clip(q+dq,self.lower,self.upper)
        return None
    def sigma(self,q):
        _,J=self.scene_module.camera_and_jac(q);J[:3]/=.4;return float(np.linalg.svd(J,compute_uv=False)[-1])
    def gripper_min_z_at_camera(self,T):
        F=T@np.linalg.inv(self.model.X);return float((self.geometry.tool_vertices@F[:3,:3].T+F[:3,3])[:,2].min())
    def preview(self,q):
        with _LOCK:
            self.geometry.set_q(q);return {'links':[T[:3,3].tolist() for T in self.model.fk(q)],'collision_boxes':[{'id':name,'min_m':lo.tolist(),'max_m':hi.tolist()} for name,(lo,hi) in zip(self.geometry.names,self.geometry.bounds)]}
    def check(self,q,scene,clearance):
        if abs(clearance-.04)>1e-8:raise ValueError('The reused v2 checker is bound to40mm; use a new verified adapter to change it')
        source=dict(self.original_scene);source['objects']=[]
        for b in scene.get('keepouts',[]):source['objects'].append({'id':b['id'],'collision_aabb_min_m':b['min_m'],'collision_aabb_max_m':b['max_m']})
        if scene.get('phase')!='background':
            for ob in scene['objects']:
                c=np.array(ob['center_m']);h=np.array(ob['size_m'])/2;source['objects'].append({'id':ob['id'],'collision_aabb_min_m':(c-h).tolist(),'collision_aabb_max_m':(c+h).tolist()})
        with _LOCK:
            saved=dict(self.scene_module.SCENE)
            try:
                self.scene_module.SCENE.clear();self.scene_module.SCENE.update(source);self.geometry.obstacles=[]
                for ob in source['objects']:
                    lo=np.array(ob['collision_aabb_min_m']);hi=np.array(ob['collision_aabb_max_m']);self.geometry.obstacles.append((ob['id'],lo,hi,self.scene_module.box_vertices(lo,hi)))
                ok,detail=self.geometry.check(q);return ok,detail.get('reason','passed')
            finally:self.scene_module.SCENE.clear();self.scene_module.SCENE.update(saved)
def create(cfg):return Adapter(cfg)
