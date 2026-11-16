"""Check measured endpoint tracking and recorded time ordering; no collision claim."""
from pathlib import Path
import argparse,json
import numpy as np
from scipy.spatial.transform import Rotation
p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--plan',type=Path,required=True);a=p.parse_args();views={v['id']:v for v in json.loads(a.plan.read_text())['views']};report={}
for phase in ['objects','background']:
 root=a.run/phase;states=[json.loads(s) for s in (root/'scan/states.jsonl').read_text().splitlines()];rows=[]
 for s in states:
  desired=np.array(views[s['planned_view_id']]['T_base_camera']);actual=np.array(s['T_base_camera']);delta=np.linalg.inv(desired)@actual
  rows.append({'frame':s['stop'],'camera_position_error_mm':float(np.linalg.norm(delta[:3,3])*1000),'camera_rotation_error_deg':float(np.rad2deg(Rotation.from_matrix(delta[:3,:3]).magnitude())),'measured_max_joint_speed_rad_s':float(np.max(np.abs(s['state_after']['qd_rad_s'])))})
 samples=json.loads((root/'trajectory.json').read_text())['samples'];ts=np.array([s.get('t_host_ns',s.get('timeline_time_ns',0)) for s in samples],dtype=np.int64)
 report[phase]={'endpoints':rows,'trajectory_samples':len(samples),'clock_domain':samples[0].get('clock_domain') if samples else None,'timestamps_strictly_increasing':bool(np.all(np.diff(ts)>0)),'max_camera_position_error_mm':max((r['camera_position_error_mm'] for r in rows),default=None),'max_camera_rotation_error_deg':max((r['camera_rotation_error_deg'] for r in rows),default=None)}
report['collision_validation']='See planning_report.json for approximate checks; this audit does not establish collision freedom'
(a.run/'motion_report.json').write_text(json.dumps(report,indent=2))
