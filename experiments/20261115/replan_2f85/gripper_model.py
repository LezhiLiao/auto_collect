from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path('/home/heidashaui/Project/data_collection/gello_software/third_party/mujoco_menagerie/robotiq_2f85')
def transform(e):
 t=np.eye(4);t[:3,3]=np.fromstring(e.get('pos','0 0 0'),sep=' ');w,x,y,z=np.fromstring(e.get('quat','1 0 0 0'),sep=' ');t[:3,:3]=Rotation.from_quat([x,y,z,w]).as_matrix();return t

def stl(name):
 b=(ROOT/'assets'/f'{name}.stl').read_bytes();dt=np.dtype([('normal','<f4',3),('v','<f4',(3,3)),('attr','<u2')]);return np.frombuffer(b,dt,offset=84)['v'].reshape(-1,3).astype(float)*.001

def build():
 parts=[]
 def walk(e,parent):
  t=parent@transform(e)
  for g in e.findall('geom'):
   cls=g.get('class','')
   if cls=='collision':v=stl(g.get('mesh'))
   elif cls in ('pad_box1','pad_box2'):
    size=np.array([.011,.004,.009375]);c=np.array([0,-.0026,.028125 if cls=='pad_box1' else .009375]);v=np.array(np.meshgrid(*[[-a,a] for a in size])).reshape(3,-1).T+c
   else:continue
   gt=t@transform(g);v=v@gt[:3,:3].T+gt[:3,3];parts.append((e.get('name')+'_'+cls,v))
  for child in e.findall('body'):walk(child,t)
 walk(ET.parse(ROOT/'2f85.xml').getroot().find('worldbody/body'),np.eye(4))
 # Conservative enclosing capsules per rigid component at nominal fully-open q=0.
 out=[]
 for name,v in parts:
  if name.startswith('base_mount'):
   # Thin mounting plate: cover its full AABB with a grid of balls.
   # Avoid a long-radius PCA capsule incorrectly extending far below the flange.
   lo=v.min(0);hi=v.max(0);grids=[np.linspace(a,b,max(2,int(np.ceil((b-a)/.006))+1)) for a,b in zip(lo,hi)]
   pts=np.array(np.meshgrid(*grids,indexing='ij')).reshape(3,-1).T
   spacing=np.array([max(np.diff(g)) for g in grids]);radius=.015+np.linalg.norm(spacing)/2
   out.append((name,pts,float(radius)));continue
  c=v.mean(0);_,_,vt=np.linalg.svd(v-c,full_matrices=False);axis=vt[0];proj=(v-c)@axis;rad=np.max(np.linalg.norm(v-c-proj[:,None]*axis,axis=1))+.015
  ts=np.linspace(proj.min(),proj.max(),max(2,int(np.ptp(proj)/.005)+2));pts=c+ts[:,None]*axis
  # Added half-grid-spacing accounts for sampled segment approximation.
  out.append((name,pts,float(rad+.0025)))
 return parts,out
PARTS,CAPS=build()
