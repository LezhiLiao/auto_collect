import runpy,contextlib,io,numpy as np,cv2,json
from scipy.spatial import cKDTree
from gripper_model import PARTS
with contextlib.redirect_stdout(io.StringIO()):v=runpy.run_path('/dev/shm/audit_live_geometry.py')
mask=np.zeros((720,1280),np.uint8);polys=[[[431,443],[450,441],[454,479],[439,537],[416,562],[412,527]],[[870,445],[891,459],[926,516],[909,546],[878,565],[860,515]]]
for p in polys:cv2.fillPoly(mask,[np.array(p)],255)
u=v['u'];pts=v['base'][mask[u[:,1],u[:,0]]>0];T=v['actual'];pts=(pts-T[:3,3])@T[:3,:3];mesh=np.concatenate([x for _,x in PARTS]);dist=cKDTree(mesh).query(pts)[0];r={'visible_finger_depth_points':len(pts),'nominal_mesh_nearest_vertex_distance_p50_p95_m':np.percentile(dist,[50,95]).tolist(),'points_tcp_p05_m':np.percentile(pts,5,axis=0).tolist(),'points_tcp_p95_m':np.percentile(pts,95,axis=0).tolist(),'mount_assumption':'2F85 nominal mount at TCP/flange, fully open q=0; 10mm component expansion plus sampling allowance','limitation':'Partial observed surfaces only; nearest vertex distances upper-bound nearest surface distances; full mount and hidden fingers not independently measured'};open('/dev/shm/replan_2f85/gripper_fit.json','w').write(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
