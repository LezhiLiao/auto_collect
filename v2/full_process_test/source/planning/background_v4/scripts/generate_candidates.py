from pathlib import Path
import json,math,time,collections,yaml
import numpy as np
from scipy.spatial.transform import Rotation
import mujoco
from safe_robot_model import Robot,ROOT
cfg=yaml.safe_load((ROOT/'config.yaml').read_text());out=ROOT/'outputs'
targets=json.loads((ROOT/'inputs/background_targets.json').read_text());patches=targets['patches']
r=Robot();hand=json.loads((ROOT/'inputs/handeye.json').read_text());K=hand['camera_profile']['render_K']
pts=np.array([p['position_m'] for p in patches]);normals=np.array([p['normal'] for p in patches]);regions=np.array([p['region'] for p in patches])
gids=np.array([mujoco.mj_name2id(r.m,mujoco.mjtObj.mjOBJ_GEOM,p['geom']) for p in patches])
hit=np.array([-1],np.int32)
def lookat(pos,center,roll):
 z=np.array(center)-pos;z/=np.linalg.norm(z);x=np.cross(z,[0,0,1]);x/=np.linalg.norm(x);y=np.cross(z,x)
 T=np.eye(4);T[:3,:3]=np.column_stack([x,y,z])@Rotation.from_euler('z',roll,degrees=True).as_matrix();T[:3,3]=pos;return T
def visible(T):
 pos=T[:3,3];rel=pts-pos;cam=rel@T[:3,:3];dist=np.linalg.norm(rel,axis=1)
 uv=cam[:,:2]/np.maximum(cam[:,2:3],1e-9)*K[:2]+K[2:]
 valid=(cam[:,2]>.06)&(uv[:,0]>40)&(uv[:,0]<1240)&(uv[:,1]>40)&(uv[:,1]<680)&(np.sum(-rel*normals,axis=1)/dist>.2)
 seen=[]
 for i in np.where(valid)[0]:
  d=mujoco.mj_ray(r.m,r.d,pos,rel[i]/dist[i],None,1,r.camera,hit)
  if hit[0]==gids[i] and abs(d-dist[i])<.006:seen.append(int(i))
 direction=pos-pts[seen];az=np.mod(np.arctan2(direction[:,1],direction[:,0])*180/np.pi,360)
 el=np.arctan2(direction[:,2],np.linalg.norm(direction[:,:2],axis=1))*180/np.pi
 bins=(az//60).astype(int)*4+np.clip((el//25).astype(int),0,3)
 return seen,bins.tolist()
base_seeds=[json.loads((ROOT/'inputs/live_start.json').read_text())['q_rad'],[1.4,-1.8,1.9,-1.7,-1.55,0],[1.8,-1.5,1.6,-1.7,-1.3,0]]
accepted=[];rejected=[];attempts=0;t0=time.time()
def attempt(base,pos,aim,warm,context=False):
 global attempts
 reasons=collections.Counter()
 for roll in cfg['sampling']['roll_deg']:
  desired=lookat(pos,aim,roll)
  for seed in [warm]+base_seeds[:2 if not context else 3]:
   seed=np.clip(np.array(seed),r.limits[:,0]+.003,r.limits[:,1]-.003);attempts+=1;q,diag=r.ik(desired,seed,maxiter=70)
   if q is None:reasons['ik_failed']+=1;continue
   for j in range(6):
    opt=q[j]+2*np.pi*np.arange(-2,3);opt=opt[(opt>r.limits[j,0]+.001)&(opt<r.limits[j,1]-.001)]
    q[j]=opt[np.argmin(abs(opt-np.array(seed)[j]))]
   ok,info=r.check(q)
   if not ok:reasons['clearance:'+str(info.get('pair'))]+=1;continue
   actual=r.camera_pose();seen,bins=visible(actual)
   if context:
    delta=np.array(aim)-actual[:3,3];dist=np.linalg.norm(delta)
    d=mujoco.mj_ray(r.m,r.d,actual[:3,3],delta/dist,None,1,r.camera,hit)
    if d>=0 and d<dist*.85:reasons['known_geometry_blocks_context_direction']+=1;continue
   else:
    if len(seen)<10 or sum(regions[i]==base['region'] for i in seen)<3:reasons['occlusion_or_framing']+=1;continue
   v=dict(base,id=len(accepted),kind='context' if context else 'surface',q_rad=q.tolist(),T_base_camera=actual.tolist(),T_base_camera_requested=desired.tolist(),roll_deg=roll,visible_patches=seen,direction_bins=bins,aim_m=np.asarray(aim).tolist(),ik=diag,screen=info)
   accepted.append(v);return q
 rejected.append(dict(base,reasons=dict(reasons),kind='context' if context else 'surface'));return warm
for anchor in targets['anchors']:
 focus=anchor['region']=='operation_area';warm=np.array(base_seeds[0],float)
 for distance in cfg['sampling']['focus_distances_m' if focus else 'secondary_distances_m']:
  for el in cfg['sampling']['focus_elevations_deg' if focus else 'secondary_elevations_deg']:
   for az in range(0,360,cfg['sampling']['azimuth_step_deg']):
    e,a=np.deg2rad([el,az]);pos=np.array(anchor['position_m'])+distance*np.array([np.cos(e)*np.cos(a),np.cos(e)*np.sin(a),np.sin(e)])
    base=dict(anchor=anchor['id'],region=anchor['region'],distance_m=distance,elevation_deg=el,azimuth_deg=az)
    warm=attempt(base,pos,anchor['position_m'],warm)
 status=dict(stage='background_candidates',anchor=anchor['id'],accepted=len(accepted),rejected=len(rejected),elapsed_s=round(time.time()-t0,1))
 (out/'progress.json').write_text(json.dumps(status));print(status,flush=True)
for aim in targets['context_aims']:
 warm=np.array(base_seeds[0],float)
 for x in [-.22,0,.22]:
  for y in [-.62,-.42]:
   for z in [.32,.50,.68]:
    pos=np.array([x,y,z]);delta=pos-np.array(aim['aim_m']);dist=np.linalg.norm(delta)
    az=float(np.mod(np.rad2deg(np.arctan2(delta[1],delta[0])),360));el=float(np.rad2deg(np.arctan2(delta[2],np.linalg.norm(delta[:2]))))
    base=dict(anchor=aim['id'],region='peripheral_context',context_label=aim['label'],distance_m=float(dist),elevation_deg=el,azimuth_deg=az)
    warm=attempt(base,pos,aim['aim_m'],warm,context=True)
result=dict(accepted=accepted,rejected=rejected,patches=patches,targets=targets,ik_attempts=attempts,elapsed_s=time.time()-t0)
(out/'candidates.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
status=dict(stage='candidates_complete',accepted=len(accepted),rejected=len(rejected),elapsed_s=time.time()-t0)
(out/'progress.json').write_text(json.dumps(status));print('CANDIDATES_DONE',status,flush=True)
