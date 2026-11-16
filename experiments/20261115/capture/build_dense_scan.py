import sys,json,numpy as np
from pathlib import Path
sys.path.insert(0,'/dev/shm/replan_2f85');import check_model as m
from planning_utils import leg
old=json.load(open('/dev/shm/executable_scan_plan.json'));s=json.load(open('/dev/shm/dense_start_state.json'));a=np.array(s['q_rad']);ok,audit=leg(a,np.array(old['views'][0]['q_rad']));assert ok,audit
views=[]
for i,v in enumerate(old['views']):
 b=np.array(v['q_rad'])
 for k in [1,2,3]:
  q=a+(b-a)*(k/3);tcp=m.robot.fk(q)@m.offset;cam=tcp@m.hand
  assert m.check(q)[0],(i,k,m.check(q))
  views.append({'target':v['target']+('' if k==3 else f'_interpolated_{k}_of_3'),'q_rad':q.tolist(),'T_base_tcp':tcp.tolist(),'T_base_camera':cam.tolist(),'original_view_index':i,'leg_fraction':k/3,'kind':'original' if k==3 else 'interpolated'})
 a=b
plan={'live_start':s,'entry_pass':True,'entry_audit':audit,'views':views,'geometry_status':'2F85 revised model and reviewed support masks; current initial connection passes; original screened joint segments subdivided without changing paths; cable geometry remains approximate','source_plan':'executable_scan_plan.json','interpolation':'joint space at 1/3, 2/3, 1; stop and acquire at each, no moving exposure','expected_frames_per_camera':331,'expected_rgb_total':662,'expected_depth_total':662,'previous_run_preserved_separately':True}
Path('/dev/shm/dense_scan_plan.json').write_text(json.dumps(plan,indent=2));print('DENSE PLAN',len(views),'stops +1 reference; entry',audit)
