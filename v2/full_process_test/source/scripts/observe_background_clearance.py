from pathlib import Path
import json,time,numpy as np
from scipy.spatial.transform import Rotation
import run_object_capture as io
ROOT=io.ROOT;PHASE=ROOT/'background'
assert json.loads((ROOT/'objects/progress.json').read_text())['status']=='complete','Wait for object phase completion'
PHASE.mkdir(exist_ok=True)
result,sample=io.raw_capture(PHASE/'clearance_observation')
state=io.post('state');ref=json.loads((ROOT/'objects/preflight/sample.json').read_text())
old=ref['cameras']['wrist'];current=sample['cameras']['wrist'];check={'status':'unavailable'}
if old['board'].get('detected') and current['board'].get('detected'):
 A=io.camera_pose(old['state_before'])@np.array(old['board']['T_camera_board_raw'])
 B=io.camera_pose(current['state_before'])@np.array(current['board']['T_camera_board_raw'])
 translation=float(np.linalg.norm(B[:3,3]-A[:3,3]));angle=float(np.degrees(Rotation.from_matrix(A[:3,:3].T@B[:3,:3]).magnitude()))
 check={'status':'passed' if translation<.008 and angle<.8 else 'changed_or_uncertain','translation_change_m':translation,'rotation_change_deg':angle,'translation_threshold_m':.008,'rotation_threshold_deg':.8,'T_base_board_raw_before':A.tolist(),'T_base_board_raw_now':B.tolist(),'scope':'reference-board consistency only; object removal and static fixtures still require image review'}
record={'device_state':state,'board_consistency':check,'images':{role:{stream:str(PHASE/'clearance_observation'/f'{role}_{stream}.png') for stream in ['color','depth']} for role in ['wrist','fixed']},'files':result['files'],'requires_visual_object_removal_review':True,'objects_removed':None,'observation_is_not_clearance_approval':True,'created_at_utc':io.now()}
io.js(PHASE/'clearance_observation.json',record);print(json.dumps(record,ensure_ascii=False))
