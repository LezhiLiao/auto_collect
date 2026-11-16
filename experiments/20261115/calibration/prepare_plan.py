"""Offline calibration proposal from local UR5e MJCF. Never commands hardware."""
from pathlib import Path
import xml.etree.ElementTree as ET
import json
import numpy as np
from scipy.spatial.transform import Rotation as R
ROOT=Path(__file__).resolve().parents[2]
MODEL=ROOT/'gello_software/third_party/mujoco_menagerie/universal_robots_ur5e/ur5e.xml'
xml=ET.parse(MODEL).getroot()
def transform(pos=None,quat=None):
 t=np.eye(4)
 if pos is not None:t[:3,3]=[float(x) for x in pos.split()]
 if quat is not None:
  w,x,y,z=[float(x) for x in quat.split()];t[:3,:3]=R.from_quat([x,y,z,w]).as_matrix()
 return t
def fk(q):
 b=xml.find('worldbody/body');t=np.eye(4);idx=0
 while b is not None:
  t=t@transform(b.get('pos'),b.get('quat'))
  j=b.find('joint')
  if j is not None:
   ax=np.array([float(x) for x in j.get('axis','0 1 0').split()]);u=np.eye(4);u[:3,:3]=R.from_rotvec(ax*q[idx]).as_matrix();t=t@u;idx+=1
  site=b.find("site[@name='attachment_site']")
  if site is not None:return t@transform(site.get('pos'),site.get('quat'))
  b=b.find('body')
 raise RuntimeError('attachment not found')
def pose(p):
 t=np.eye(4);t[:3,:3]=R.from_rotvec(p[3:]).as_matrix();t[:3,3]=p[:3];return t
if __name__=='__main__':
 rows=json.loads((ROOT/'auto_recons/20261028_234455/trajectory.json').read_text())['samples'][::40]
 offsets=np.array([np.linalg.inv(fk(x['q_rad']))@pose(x['tcp_base_m_rad']) for x in rows])
 center=np.median(offsets[:,:3,3],axis=0)
 rot=R.from_matrix(offsets[:,:3,:3]);mean=rot.mean()
 err=np.linalg.norm(offsets[:,:3,3]-center,axis=1)
 print(json.dumps({'samples':len(rows),'attachment_T_tcp_translation_m':center.tolist(),'attachment_T_tcp_rotation_vector':mean.as_rotvec().tolist(),'offset_spread_max_m':float(err.max()),'offset_spread_p95_m':float(np.percentile(err,95)),'offset_rotation_spread_max_deg':float(np.rad2deg((mean.inv()*rot).magnitude()).max())},indent=2))
