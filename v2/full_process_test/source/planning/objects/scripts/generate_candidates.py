from pathlib import Path
import json,math,time,collections,argparse,yaml
import numpy as np
from scipy.spatial.transform import Rotation
import mujoco
from robot_model import Robot,ROOT
ap=argparse.ArgumentParser();ap.add_argument('--pilot',action='store_true');args=ap.parse_args()
cfg=yaml.safe_load((ROOT/'config.yaml').read_text())
scene=json.loads((ROOT/cfg['scene']).resolve().read_text())
hand=json.loads((ROOT/'inputs/handeye.json').read_text())
targets=[o for o in scene['regions'] if o['role']=='object_candidate' and (cfg['targets']=='all_object_candidates' or o['id'] in cfg['targets'])]
assert targets, 'No matching targets'
robot=Robot();K=hand['camera_profile']['render_K'];width=hand['camera_profile']['width'];height=hand['camera_profile']['height']
def lookat(pos,center,roll):
 z=center-pos;z/=np.linalg.norm(z);up=np.array([0.,0.,1.]);x=np.cross(z,up);x/=np.linalg.norm(x);y=np.cross(z,x)
 t=np.eye(4);t[:3,:3]=np.column_stack((x,y,z))@Rotation.from_euler('z',roll,degrees=True).as_matrix();t[:3,3]=pos;return t
def surfaces(o):
 rot=np.array(o['rotation_base_from_box'])
 points=[];normals=[];faces=[]
 for axis,sign,name in [(0,-1,'-X'),(0,1,'+X'),(1,-1,'-Y'),(1,1,'+Y'),(2,1,'top')]:
  other=[i for i in range(3) if i!=axis]
  for a in [-.32,0,.32]:
   for b in [-.32,0,.32]:
    p=np.zeros(3);p[axis]=sign*o['size_m'][axis]/2;p[other[0]]=a*o['size_m'][other[0]];p[other[1]]=b*o['size_m'][other[1]]
    n=np.zeros(3);n[axis]=sign
    points.append(rot@p+o['center_m']);normals.append(rot@n);faces.append(name)
 return np.array(points),np.array(normals),faces
data={o['id']:surfaces(o) for o in targets}
geomid={o['id']:mujoco.mj_name2id(robot.m,mujoco.mjtObj.mjOBJ_GEOM,'env_'+o['id']) for o in targets}
def visible(o,camera):
 pts,norm,faces=data[o['id']];pos=camera[:3,3];R=camera[:3,:3]
 cam=(pts-pos)@R
 uv=cam[:,:2]/np.maximum(cam[:,2:3],1e-9)*np.array(K[:2])+np.array(K[2:])
 dirs=pos-pts;distance=np.linalg.norm(dirs,axis=1)
 valid=(np.sum(dirs*norm,axis=1)/distance>.2)&(cam[:,2]>.05)&(uv[:,0]>40)&(uv[:,0]<width-40)&(uv[:,1]>40)&(uv[:,1]<height-40)
 ids=[];hit=np.array([-1],np.int32)
 for i in np.where(valid)[0]:
  direction=(pts[i]-pos)/distance[i]
  d=mujoco.mj_ray(robot.m,robot.d,pos,direction,None,1,robot.camera,hit)
  if hit[0]==geomid[o['id']] and abs(d-distance[i])<.006:ids.append(int(i))
 return ids
seeds=[np.array([1.0691033601760864, -1.331208811407425, 1.518562142048971, -1.7352024517455042, -1.593992058430807, -0.36651879945863897]),np.array([1.7,-1.8,1.9,-1.7,-1.55,0.]),np.array([1.7,-1.6,-1.8,1.7,1.55,0.])]
accepted=[];rejected=[];stats=collections.Counter();attempts=0;start=time.time()
out=ROOT/'outputs';prefix='pilot_' if args.pilot else ''
objects=targets[:1] if args.pilot else targets
azs=[0,90,180,270] if args.pilot else list(range(0,360,cfg['sampling']['azimuth_step_deg']))
els=[15,40,80] if args.pilot else cfg['sampling']['elevation_deg']
for oi,o in enumerate(objects):
 warm=seeds[0].copy();count0=len(accepted)
 for dist in ([.20,.30] if args.pilot else cfg['sampling']['distance_m']):
  for el in els:
   for az in azs:
    theta,phi=np.radians([az,el]);direction=np.array([np.cos(phi)*np.cos(theta),np.cos(phi)*np.sin(theta),np.sin(phi)])
    pos=np.array(o['center_m'])+dist*direction
    base=dict(target=o['id'],azimuth_deg=az,elevation_deg=el,distance_m=dist)
    reasons=collections.Counter();found=None
    for roll in cfg['sampling']['roll_deg']:
     camera=lookat(pos,np.array(o['center_m']),roll)
     candidates=[warm,seeds[0],seeds[1]]
     if roll in [90,270]:candidates=[warm,seeds[2]]
     for seed in candidates:
      attempts+=1
      q,diag=robot.ik(camera,seed,maxiter=65)
      if q is None:reasons['ik_failed']+=1;continue
      # Keep equivalent joint branches near seed without violating native model limits.
      for j in range(6):
       choices=q[j]+2*np.pi*np.arange(-2,3)
       choices=choices[(choices>robot.limits[j,0]+.002)&(choices<robot.limits[j,1]-.002)]
       if len(choices):q[j]=choices[np.argmin(abs(choices-seed[j]))]
      ok,collision=robot.check(q)
      if not ok:reasons['collision:'+str(collision.get('pair'))]+=1;continue
      actual=robot.camera_pose();vis=visible(o,actual)
      if len(vis)<7:reasons['occlusion_or_framing']+=1;continue
      found=dict(**base,roll_deg=roll,q_rad=q.tolist(),T_base_camera=actual.tolist(),visible_patches=vis,visible_faces=sorted(set(data[o['id']][2][i] for i in vis)),ik=diag,screen=collision)
      warm=q.copy();break
     if found is not None:break
    if found is not None:
     found['id']=len(accepted);accepted.append(found);stats['accepted']+=1
    else:
     rejected.append(dict(**base,reasons=dict(reasons)));stats['rejected']+=1
    if (len(accepted)+len(rejected))%40==0:
     status=dict(stage='candidate_screen',target=o['id'],processed=len(accepted)+len(rejected),accepted=len(accepted),ik_attempts=attempts,elapsed_s=round(time.time()-start,1))
     (out/(prefix+'progress.json')).write_text(json.dumps(status));print(status,flush=True)
 (out/(prefix+'candidates.json')).write_text(json.dumps(dict(accepted=accepted,rejected=rejected,patches={k:dict(points=v[0].tolist(),normals=v[1].tolist(),faces=v[2]) for k,v in data.items()},metrics=dict(stats),ik_attempts=attempts,elapsed_s=time.time()-start),indent=2))
 print('TARGET_DONE',o['id'],'accepted',len(accepted)-count0,'elapsed_s',round(time.time()-start,1),flush=True)
status=dict(stage='candidates_complete',accepted=len(accepted),rejected=len(rejected),elapsed_s=time.time()-start)
(out/(prefix+'progress.json')).write_text(json.dumps(status));print(status,flush=True)
