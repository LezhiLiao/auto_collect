"""Robot-independent optical camera view proposals; no execution authorization."""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

def look_at(position,target,roll=0.):
    z=np.asarray(target)-position;z/=np.linalg.norm(z)
    up=np.array([0.,0.,1.])
    if abs(z@up)>.98:up=np.array([0.,1.,0.])
    x=np.cross(z,up);x/=np.linalg.norm(x);y=np.cross(z,x)
    t=np.eye(4);t[:3,:3]=np.column_stack([x,y,z])@Rotation.from_rotvec([0,0,roll]).as_matrix();t[:3,3]=position
    return t

def generate(profile):
    handeye=np.array(profile['T_control_camera']);views=[]
    for target in profile['targets']:
        center=np.array(target['center_base_m'],float)
        for elevation in target['elevations_deg']:
            azimuths=np.arange(0,360,profile['azimuth_step_deg'])
            if int(elevation)%2:azimuths=azimuths[::-1]
            for azimuth in azimuths:
                a,e=np.deg2rad([azimuth,elevation]);radius=target['distance_m']
                pos=center+radius*np.array([np.cos(e)*np.cos(a),np.cos(e)*np.sin(a),np.sin(e)])
                for roll in profile['roll_deg']:
                    tc=look_at(pos,center,np.deg2rad(roll));tw=tc@np.linalg.inv(handeye)
                    views.append(dict(id=len(views),phase=target['phase'],target=target['name'],azimuth_deg=float(azimuth),elevation_deg=elevation,roll_deg=roll,T_base_camera=tc.tolist(),T_base_control=tw.tolist(),status='candidate_requires_ik_collision_visibility'))
    return {'format':'camera_scan_plan_v1','frame_convention':'T_A_B maps B to A; optical +Z forward,+X right,+Y down; metres','profile':profile,'views':views,'real_execution_ready':False}
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--profile',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();plan=generate(json.loads(a.profile.read_text()));a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(plan,indent=2));print(len(plan['views']),'candidate views')
