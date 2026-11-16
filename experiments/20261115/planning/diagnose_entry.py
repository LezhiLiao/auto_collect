from pathlib import Path
import sys,json,collections,itertools,numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares
from matplotlib.path import Path as Polygon
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
root=Path('/home/heidashaui/Project/data_collection');sys.path.insert(0,str(root/'auto_recons/261115_photo_scan_plan'));import screen_offcenter as robot
p=Path('/dev/shm/video_plan');scene=json.loads((p/'current_scene.json').read_text());cloud=np.load(p/'current_scene_clouds.npz');T=np.array(scene['T_base_table']);origin=T[:3,3];axes=T[:3,:3];normal=axes[:,2];domain=Polygon(scene['table_polygon_xy_m']);targets={k:np.array(v['visible_surface_target_base_m']) for k,v in scene['targets'].items()};targets['environment']=np.mean(list(targets.values()),axis=0);targets['environment']-=normal*((targets['environment']-origin)@normal)
robot.n=normal;robot.d=-normal@origin;robot.boxes=[];robot.object_boxes=[]
for name,v in scene['targets'].items():
 pos=np.array(v['visible_surface_target_base_m']);r=v['assumed_radius_m'];lo=pos-np.array([r+.015,r+.015,.10]);hi=pos+np.array([r+.015,r+.015,.035]);lo[2]=min(lo[2],-.035);robot.object_boxes.append((name,lo,hi))
support=np.array(cloud['support']);tree=cKDTree(support);pad=scene['support_additional_padding_m'];hand=np.array(json.loads((root/'auto_recons/261115_fresh_calibration/actual_run_01/fresh_handeye_result.json').read_text())['T_tcp_wrist_camera']);q0=robot.q0;offset=robot.offset
hist=json.loads((root/'auto_recons/20261028_234455/trajectory.json').read_text())['samples'];hq=np.array([v['q_rad'] for v in hist]);hp=np.array([v['tcp_base_m_rad'][:3] for v in hist]);htree=cKDTree(hp)
def check(q):
 ok,reason,detail=robot.check(q)
 if not ok:return False,reason,detail
 minimum=999.
 for depth,name,points,radius in robot.geoms(q):
  dist=float(np.min(tree.query(points)[0])-radius-pad);minimum=min(minimum,dist)
  if dist<.015:return False,'video_support_envelope',{'link':name,'remaining_clearance_m':dist}
 return True,'approximate_pass',{'support_clearance_m':minimum,**detail}

state=json.loads(Path('/dev/shm/real_preview_20261115_133616_utc/scan/states.jsonl').read_text())['state_after'];qa=np.array(state['q_rad']);plan=json.loads((p/'video_trajectory_plan.json').read_text());qb=np.array(plan['views'][0]['q_rad']);rows=[]
for fraction in np.linspace(0,1,max(2,int(np.max(abs(qb-qa))/.005)+2)):
 q=qa+(qb-qa)*fraction;ok,reason,detail=check(q)
 rows.append({'fraction':float(fraction),'pass':ok,'reason':reason,'detail':detail})
fail=[x for x in rows if not x['pass']];report={'samples':len(rows),'failed_samples':len(fail),'failure_reasons':dict(collections.Counter(x['reason'] for x in fail)),'last_failure_fraction':max([x['fraction'] for x in fail],default=None),'rows':rows,'motion_commands_sent':False,'note':'Original conservative geometry, diagnostics only; no initial collisions waived'}
(p/'live_entry_full_diagnostic.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k!='rows'},indent=2))
