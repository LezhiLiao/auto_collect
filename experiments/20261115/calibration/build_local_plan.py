"""Prepare wrist-only calibration candidates; no execution and no collision certification."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
from prepare_plan import fk,pose,ROOT
out=Path(__file__).resolve().parent
pre=ROOT/'auto_recons/261115_hardware_preflight'
meta=json.loads((pre/'camera_preflight.json').read_text())['cameras']['wrist']
s=meta['state_after']; q0=np.array(s['q_rad']);tcp0=pose(s['tcp_base_m_rad'])
calpath=Path('/home/heidashaui/Project/sim2real_deploy/handeye_calibration/data/calibration_20261014_184159/camera_extrinsics.json')
old=json.loads(calpath.read_text()); hand=np.array(old['transforms']['tcp_T_wrist_camera'])
offset=np.linalg.inv(fk(q0))@tcp0
board0=np.array(json.loads((pre/'board_pose_check.json').read_text())['T_camera_board']);worldboard=tcp0@hand@board0
pts=np.ones((88,4));pts[:,:2]=np.mgrid[0:11,0:8].T.reshape(-1,2)*.010;pts[:,2]=0
intr=meta['streams']['color'];corners=[];views=[]
views.append({'id':0,'q_rad':q0.tolist(),'kind':'center'})
for joint in [3,4,5]:
 for degrees in [-6,-3,3,6]:
  q=q0.copy();q[joint]+=np.deg2rad(degrees)
  tcp=fk(q)@offset;camera=tcp@hand
  points=(np.linalg.inv(camera)@worldboard@pts.T).T
  uv=points[:,:2]/points[:,2,None]*[intr['fx'],intr['fy']]+[intr['ppx'],intr['ppy']]
  visible=bool(np.all(points[:,2]>.15) and np.all(uv>[50,50]) and np.all(uv<[1230,670]))
  views.append({'id':len(views),'q_rad':q.tolist(),'kind':'sample','joint_index':joint,'joint_delta_deg':degrees,'predicted_TCP':tcp.tolist(),'predicted_board_in_image_with_50px_margin':visible,'predicted_camera_translation_from_center_m':float(np.linalg.norm(camera[:3,3]-(tcp0@hand)[:3,3]))})
  views.append({'id':len(views),'q_rad':q0.tolist(),'kind':'return_to_center'})
axes=np.array([(R.from_matrix(tcp0[:3,:3]).inv()*R.from_matrix(np.array(v['predicted_TCP'])[:3,:3])).as_rotvec() for v in views if v['kind']=='sample'])
report={'status':'proposal_only_not_hardware_ready','motion_commands_sent':False,'pattern':[11,8],'square_size_m':.010,'user_confirmed_old_installation_unchanged':True,'fresh_calibration_required':True,'historical_handeye_role':'bootstrap_visibility_only_not_new_result','historical_handeye_source':str(calpath),'center_state':s,'views':views,'sample_pose_count':12,'center_and_return_count':13,'proposed_joint_speed_rad_s':.03,'proposed_joint_acceleration_rad_s2':.08,'rotation_excitation_singular_values_rad':np.linalg.svd(axes,compute_uv=False).tolist(),'safety_scope':'first three joints stay fixed; only one wrist joint displaced per excursion; each excursion returns to center','collision_validation':'NOT DONE: current full swept assembly/environment geometry and attached hardware clearance are not validated','visibility_limitations':'nominal FK fitted to current TCP plus prior handeye; undistorted optical projection only; does not establish unoccluded board visibility','operator_geometry_needed':'Verify unobstructed clearance around all moving wrist links, open gripper, camera, bracket and cables. Candidate ±6 degree wrist motion is not approved merely because camera sees board.'}
(out/'calibration_motion_proposal.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k not in ('views','center_state')},indent=2));print('visible samples',sum(v.get('predicted_board_in_image_with_50px_margin',False) for v in views))
