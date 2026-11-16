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
accepted=[];rejected=collections.Counter()
for name,target in targets.items():
 radii=[.45,.60,.70] if name=='environment' else [.38,.50,.65]
 for dist,elev,az in itertools.product(radii,[35,55,75,90],range(0,360,30)):
  e,a=np.deg2rad([elev,az]);pos=target+axes@(dist*np.array([np.cos(e)*np.cos(a),np.cos(e)*np.sin(a),np.sin(e)]));xy=((pos-origin)@axes)[:2]
  if not domain.contains_point(xy):rejected['outside_observed_table_domain']+=1;continue
  z=target-pos;z/=np.linalg.norm(z);xx=np.cross(z,normal)
  if np.linalg.norm(xx)<1e-5:xx=axes[:,0].copy()
  xx/=np.linalg.norm(xx);yy=np.cross(z,xx);rots=[np.column_stack([xx,yy,z])@R.from_rotvec([0,0,np.deg2rad(r)]).as_matrix()@R.from_rotvec([np.deg2rad(-12),0,0]).as_matrix() for r in [0,90,180,270]];rot=min(rots,key=lambda rr:float((rr@hand[:3,:3].T)[:,2]@normal));cam=np.eye(4);cam[:3,:3]=rot;cam[:3,3]=pos;tcp=cam@np.linalg.inv(hand);pc=rot.T@(target-pos);uv=pc[:2]/pc[2]*[655.1,654.2]+[637.4,352.7];rad=scene['targets'][name]['assumed_radius_m'] if name!='environment' else .04;rp=655.1*rad/pc[2]
  if name!='environment' and (np.any(uv-rp<[40,40]) or np.any(uv+rp>[1240,432])):rejected['target_framing']+=1;continue
  def error(q):
   actual=robot.fk(q)@offset;return np.r_[(actual[:3,3]-tcp[:3,3])*5,R.from_matrix(tcp[:3,:3].T@actual[:3,:3]).as_rotvec()]
  best=None;last_reason='IK';detail={}
  for rot_try in sorted(rots,key=lambda rr:float((rr@hand[:3,:3].T)[:,2]@normal)):
   if np.rad2deg(np.arccos(np.clip(-(rot_try@hand[:3,:3].T)[:,2]@normal,-1,1)))>50:continue
   cam[:3,:3]=rot_try;tcp=cam@np.linalg.inv(hand)
   seed_h=hq[htree.query(tcp[:3,3])[1]]
   seeds=[seed_h,q0,q0+np.array([0,0,-1.3,1.3,0,0]),q0+np.array([1.4,-.6,.5,0,0,0])]
   for seed in seeds:
    sol=least_squares(error,seed,bounds=(-np.ones(6)*2*np.pi,np.ones(6)*2*np.pi),max_nfev=75);err=error(sol.x)
    if np.linalg.norm(err[:3])/5>=.002 or np.linalg.norm(err[3:])>=.01:continue
    ok,why,dd=check(sol.x);last_reason=why
    if ok:best=sol.x;detail=dd;break
   if best is not None:break
  if best is None:rejected[last_reason]+=1;continue
  if any(np.linalg.norm(best-np.array(v['q_rad']))<.015 and v['target']==name for v in accepted):continue
  accepted.append({'target':name,'azimuth_deg':az,'elevation_deg':elev,'distance_m':dist,'q_rad':best.tolist(),'T_base_camera':cam.tolist(),'T_base_tcp':tcp.tolist(),'target_base_m':target.tolist(),'predicted_target_px':uv.tolist(),'clearance':detail})
 print(name,'accepted total',len(accepted),flush=True)
# Select distinct horizontal sectors; select elevation extremes as extra observations.
selected=[]
for name in targets:
 vv=[v for v in accepted if v['target']==name]
 for az in range(0,360,30):
  options=[v for v in vv if v['azimuth_deg']==az and v['elevation_deg']<90]
  if options:selected.append(max(options,key=lambda v:min(v['clearance']['table_clearance_m'],v['clearance']['support_clearance_m'])))
 for elevation in [35,90]:
  options=[v for v in vv if v['elevation_deg']==elevation and v not in selected]
  if options:selected.append(max(options,key=lambda v:v['clearance']['support_clearance_m']))
# Connect selected views greedily, sampling every <=0.01 rad. This is NOT a live-start route.
remaining=list(range(len(selected)));route=[];edges=[];unconnected=[]
if remaining:
 current=min(remaining,key=lambda i:np.linalg.norm(np.array(selected[i]['q_rad'])-q0));remaining.remove(current);route=[selected[current]]
 while remaining:
  qa=np.array(route[-1]['q_rad']);found=None
  for idx in sorted(remaining,key=lambda j:np.linalg.norm(np.array(selected[j]['q_rad'])-qa)):
   qb=np.array(selected[idx]['q_rad']);count=max(2,int(np.max(np.abs(qb-qa))/.01)+2);ok=True
   for fraction in np.linspace(0,1,count):
    ok,why,detail=check(qa+(qb-qa)*fraction)
    if not ok:break
   if ok:found=idx;edges.append({'from':len(route)-1,'to':len(route),'samples':count,'max_joint_step_rad':.01});break
  if found is None:unconnected=[selected[i] for i in remaining];break
  route.append(selected[found]);remaining.remove(found)
  if len(route)%10==0:print('route',len(route),'remaining',len(remaining),flush=True)
coverage={}
for name in targets:
 vv=[v for v in route if v['target']==name];coverage[name]={'capture_poses':len(vv),'azimuth_sectors_of_12':len(set(v['azimuth_deg'] for v in vv if v['elevation_deg']<90)),'elevation_levels_deg':sorted(set(v['elevation_deg'] for v in vv))}
report={'scene_source':'video_multiview/current_scene.json','accepted_candidate_count':len(accepted),'rejections':dict(rejected),'route_count':len(route),'unconnected_count':len(unconnected),'views':route,'unconnected_views':unconnected,'sampled_edges':edges,'accepted_candidates':accepted,'coverage':coverage,'motion_commands_sent':False,'real_execution_ready':False,'live_start_connection_checked':False,'geometry_status':'nominal padded link/tool capsules + video support surface cloud with 7cm added envelope, table/assumed object bounds; cables and occluded geometry incomplete; sampled not continuous certified','scene_snapshot':'video scene; separate native policy is operating and may move objects','T_base_table':T.tolist(),'table_polygon_xy_m':scene['table_polygon_xy_m'],'targets':scene['targets']};(p/'video_trajectory_plan.json').write_text(json.dumps(report,indent=2))
# Positions first; orientations separately.
conv=lambda pts:(pts-origin)@axes*100
poly=np.c_[np.array(scene['table_polygon_xy_m'])*100,np.zeros(len(scene['table_polygon_xy_m']))];fig=plt.figure(figsize=(14,6));ax=fig.add_subplot(121,projection='3d');ax.add_collection3d(Poly3DCollection([poly],alpha=.18,facecolor='gray'));ss=conv(support[::8]);ax.scatter(*ss.T,s=1,color='red',alpha=.3,label='Observed support')
cs=conv(np.array([v['T_base_camera'] for v in route])[:,:3,3]);ax.scatter(*cs.T,s=12,color='#e46a19',label='Planned capture poses');ax.plot(*cs.T,lw=.6,color='#e46a19');ax.set(xlabel='Table X cm',ylabel='Table Y cm',zlabel='Table Z cm');ax.view_init(27,-55);ax.legend(fontsize=8)
ax=fig.add_subplot(122);ax.fill(poly[:,0],poly[:,1],color='gray',alpha=.15);ax.scatter(ss[:,0],ss[:,1],s=1,color='red',alpha=.3);ax.plot(cs[:,0],cs[:,1],color='#e46a19',lw=.7);ax.scatter(cs[:,0],cs[:,1],s=12,color='#e46a19')
for name,t in targets.items():
 if name=='environment':tt=conv(t);ax.scatter(tt[0],tt[1],color='black',marker='+');continue
 tt=conv(t);ax.scatter(tt[0],tt[1],color='green');ax.annotate(name,tt[:2],fontsize=7)
ax.axis('equal');ax.set(xlabel='Table X cm',ylabel='Table Y cm');ax.grid(alpha=.2);fig.suptitle('Video-scene candidate route: approximate model checks only; live start NOT checked');fig.tight_layout();fig.savefig(p/'video_route_positions.png',dpi=150)
fig=plt.figure(figsize=(12,5));ax=fig.add_subplot(121,projection='3d')
for v in route[::max(1,len(route)//24)]:
 tt=np.array(v['T_base_camera']);o=conv(tt[:3,3]);z=axes.T@tt[:3,2];ax.quiver(*o,*z,length=8,color='blue');ax.scatter(*o,s=6,color='orange')
ax.set(xlabel='Table X cm',ylabel='Table Y cm',zlabel='Table Z cm',title='Camera optical +Z directions');ax=fig.add_subplot(122)
for key,label in [('camera','Camera optical +Z'),('tcp','TCP +Z')]:
 z=np.array([v['T_base_'+key] for v in route])[:,:3,2]@axes;tilt=np.rad2deg(np.arccos(np.clip(-z[:,2],-1,1)));az=np.rad2deg(np.arctan2(z[:,1],z[:,0]));ax.scatter(az,tilt,s=12,label=label)
ax.set(xlabel='Table azimuth deg',ylabel='Tilt from downward normal deg');ax.legend();ax.grid(alpha=.2);fig.tight_layout();fig.savefig(p/'video_route_orientations.png',dpi=150)
print(json.dumps({k:report[k] for k in ['accepted_candidate_count','rejections','route_count','unconnected_count','coverage']},indent=2),flush=True)
