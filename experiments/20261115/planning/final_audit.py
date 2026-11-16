from pathlib import Path
import sys,json,numpy as np,csv,hashlib
from scipy.spatial.transform import Rotation as R
root=Path('/home/heidashaui/Project/data_collection');sys.path.insert(0,str(root/'auto_recons/261115_photo_scan_plan'));import screen_offcenter as robot
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
p=Path('/dev/shm/video_plan');d=json.loads((p/'video_trajectory_plan.json').read_text());q=np.array([v['q_rad'] for v in d['views']]);assert np.all(abs(q[:,2])<=3.1415) and np.all(abs(q)<=6.28319);hand=np.array(json.loads((root/'auto_recons/261115_fresh_calibration/actual_run_01/fresh_handeye_result.json').read_text())['T_tcp_wrist_camera']);T=np.array(d['T_base_table']);origin=T[:3,3];axes=T[:3,:3];C=np.array([v['T_base_camera'] for v in d['views']]);P=np.array([v['T_base_tcp'] for v in d['views']]);pos=[];rot=[]
for qq,pp,cc in zip(q,P,C):
 actual=robot.fk(qq)@robot.offset;pos.append(np.linalg.norm(actual[:3,3]-pp[:3,3]));rot.append(np.rad2deg(R.from_matrix(pp[:3,:3].T@actual[:3,:3]).magnitude()));assert np.max(abs(pp@hand-cc))<1e-9
assert max(pos)<.002 and max(rot)<np.rad2deg(.01);assert len(d['sampled_edges'])==len(q)-1
sampled=[];leg_ids=[]
for i,(a,b) in enumerate(zip(q[:-1],q[1:])):
 n=max(2,int(np.max(abs(b-a))/.01)+2)
 for alpha in np.linspace(0,1,n):sampled.append(a+(b-a)*alpha);leg_ids.append(i)
sampled=np.array(sampled);cams=np.array([(robot.fk(qq)@robot.offset@hand)[:3,3] for qq in sampled]);np.savez_compressed(p/'planned_joint_path.npz',q_rad=sampled,leg_indices=leg_ids,T_base_table=T,camera_positions_base_m=cams)
with (p/'capture_waypoints.csv').open('w') as f:
 w=csv.writer(f);w.writerow(['view','target','camera_x_m','camera_y_m','camera_z_m','tcp_x_m','tcp_y_m','tcp_z_m','tcp_rx_rad','tcp_ry_rad','tcp_rz_rad',*[f'q{i}_rad' for i in range(1,7)]])
 for i,v in enumerate(d['views']):pp=np.array(v['T_base_tcp']);cc=np.array(v['T_base_camera']);w.writerow([i,v['target'],*cc[:3,3],*pp[:3,3],*R.from_matrix(pp[:3,:3]).as_rotvec(),*v['q_rad']])
manual=json.loads((root/'auto_recons/20261028_234455/trajectory.json').read_text())['samples'];mh=np.array([v['tcp_base_m_rad'] for v in manual]);oldhand=np.array(json.loads(Path('/home/heidashaui/Project/sim2real_deploy/handeye_calibration/data/calibration_20261014_184159/camera_extrinsics.json').read_text())['transforms']['tcp_T_wrist_camera']);mpos=mh[:,:3]+R.from_rotvec(mh[:,3:]).as_matrix()@oldhand[:3,3];oldn=np.array([-.0021541191206862795,.019461797597631832,.9998082807244011]);oldx=np.array([1.,0,0]);oldx-=oldn*(oldx@oldn);oldx/=np.linalg.norm(oldx);oldaxes=np.column_stack([oldx,np.cross(oldn,oldx),oldn]);span=np.ptp(C[:,:3,3]@axes,axis=0)*100;manualspan=np.ptp(mpos@oldaxes,axis=0)*100
cov={}
for name,v in d['coverage'].items():
 vv=[r for r in d['views'] if r['target']==name];cov[name]={**v,'missing_azimuth_sectors_deg':sorted(set(range(0,360,30))-set(r['azimuth_deg'] for r in vv if r['elevation_deg']<90))}
audit={'capture_waypoints':len(q),'connected_sampled_legs':len(q)-1,'sampled_joint_configurations':len(sampled),'joint_limits_pass':True,'max_FK_position_error_m':max(pos),'max_FK_orientation_error_deg':max(rot),'control_to_camera_transform_identity_pass':True,'camera_span_table_cm':span.tolist(),'manual_camera_span_own_table_cm':manualspan.tolist(),'comparison_limitation':'Base and board moved; compare extents/directional diversity, not unregistered pointwise overlap','camera_tilt_from_downward_deg':np.percentile(np.rad2deg(np.arccos(np.clip(-C[:,:3,2]@axes[:,2],-1,1))),[0,100]).tolist(),'TCP_tilt_from_downward_deg':np.percentile(np.rad2deg(np.arccos(np.clip(-P[:,:3,2]@axes[:,2],-1,1))),[0,100]).tolist(),'constant_speed_joint_travel_minutes_at_0_03_rad_s':float(sum(np.max(abs(b-a))/.03 for a,b in zip(q[:-1],q[1:]))/60),'coverage':cov,'real_execution_ready':False,'live_entry_path_checked':False,'assumptions':'Video snapshot + approximate robot/tool collision volumes; cable sweep/hidden geometry and current changed scene not fully verified'};(p/'final_plan_audit.json').write_text(json.dumps(audit,indent=2))
conv=lambda pp:(pp-origin)@axes*100;poly=np.c_[np.array(d['table_polygon_xy_m'])*100,np.zeros(len(d['table_polygon_xy_m']))];sc=np.load(p/'current_scene_clouds.npz')['support'];ss=conv(sc[::8]);cp=conv(C[:,:3,3]);path=conv(cams[::max(1,len(cams)//4000)])
fig=plt.figure(figsize=(14,6));ax=fig.add_subplot(121,projection='3d');ax.add_collection3d(Poly3DCollection([poly],alpha=.18,facecolor='gray'));ax.scatter(*ss.T,s=1,color='red',alpha=.2,label='Estimated support surfaces');ax.plot(*path.T,lw=.55,color='#e46a19',label='FK of sampled joint path');ax.scatter(*cp.T,s=10,color='#e46a19');ax.set(xlabel='Table X cm',ylabel='Table Y cm',zlabel='Table Z cm');ax.view_init(27,-55);ax.legend(fontsize=7);ax=fig.add_subplot(122);ax.fill(poly[:,0],poly[:,1],color='gray',alpha=.15);ax.scatter(ss[:,0],ss[:,1],s=1,color='red',alpha=.2);ax.plot(path[:,0],path[:,1],lw=.6,color='#e46a19');ax.scatter(cp[:,0],cp[:,1],s=9,color='#e46a19')
for name,v in d['targets'].items():tt=conv(np.array(v['visible_surface_target_base_m']));ax.scatter(tt[0],tt[1],s=20,color='green');ax.annotate(name,tt[:2],fontsize=7)
ax.axis('equal');ax.set(xlabel='Table X cm',ylabel='Table Y cm');ax.grid(alpha=.2);fig.suptitle('110 capture poses / 109 model-screened connections — no live entry / no hardware execution');fig.tight_layout();fig.savefig(p/'video_route_positions.png',dpi=150)
print(json.dumps({k:v for k,v in audit.items() if k!='coverage'},indent=2))
