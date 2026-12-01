from pathlib import Path
import json,math,cv2,numpy as np
from scipy.optimize import least_squares
r=Path(__file__).resolve().parents[1]
out=r/'outputs'
cams={k:json.loads((out/('camera_'+k+'.json')).read_text()) for k in ['x','y']}
P={k:np.array(v['K'])@np.column_stack((v['R_world_to_camera'],v['t_world_to_camera'])) for k,v in cams.items()}
def project(k,xyz):
 a=np.column_stack((xyz,np.ones(len(xyz))))@P[k].T
 return a[:,:2]/a[:,2:3]
def plane(k,uv,z=0):
 pp=P[k];h=pp[:,[0,1,3]].copy();h[:,2]+=pp[:,2]*z
 v=np.linalg.inv(h)@np.r_[uv,1.]
 return np.r_[v[:2]/v[2],z]
def tri(px,py):
 p=cv2.triangulatePoints(P['x'],P['y'],np.array(px).reshape(2,1)*4.76,np.array(py).reshape(2,1)*4.76)
 return (p[:3]/p[3]).ravel()
base=tri((235.,695.),(582.,473.))
angles=[]
for k,t in [('x',0),('y',np.pi/2)]:
 fw=np.array(cams[k]['forward_world'])
 angles.append(t-np.arctan2(fw[1],fw[0]))
theta=float(np.mean(angles))
R=np.array([[np.cos(theta),-np.sin(theta),0],[np.sin(theta),np.cos(theta),0],[0,0,1]])
def to_base(p):return (np.array(p)-base)@R.T
def from_base(p):return np.array(p)@R+base
def cube(q):
 x,y,s=q
 return np.array([[x+dx*s/2,y+dy*s/2,z] for dx in [-1,1] for dy in [-1,1] for z in [0,s]])
def cylinder(q):
 x,y,d,h=q
 a=np.arange(64)*2*np.pi/64
 return np.array([[x+d/2*np.cos(t),y+d/2*np.sin(t),z] for z in [0,h] for t in a])
def bbox(k,pts):
 p=project(k,pts);return np.r_[p.min(0),p.max(0)]
def detected_bbox(k,col,idx):
 b=cams[k]['color_components'][col][idx]['bbox'];return np.array([b[0],b[1],b[0]+b[2],b[1]+b[3]],float)
def bb1200(v):return np.array(v,dtype=float)*4.76
fits={}
for name,col,ix,iy in [('green_cube','green',1,1),('red_cube','red',1,0),('yellow_cube','yellow',1,0)]:
 bx=detected_bbox('x',col,ix);by=detected_bbox('y',col,iy)
 init=plane('y',[(by[0]+by[2])/2,by[3]])[:2]
 weights={'x':np.ones(4),'y':np.ones(4)}
 if name=='yellow_cube':weights['x'][2]=.2
 if name=='red_cube':weights['y'][1]=.35
 obs={'x':bx,'y':by}
 def residual(q):return np.concatenate([(bbox(k,cube(q))-obs[k])*weights[k] for k in obs])
 sol=least_squares(residual,np.r_[init,.05],bounds=([-2,-2,.015],[2,2,.15]),loss='soft_l1',f_scale=10)
 q=sol.x
 fits[name]=dict(kind='box',params=q.tolist(),center_world=[q[0],q[1],q[2]/2],size_world=[q[2]]*3,fit_rms_px=float(np.sqrt(np.mean(residual(q)**2))),bbox_observations={k:v.tolist() for k,v in obs.items()},inference='agent-selected color components; equal-edge upright box silhouette fit; occluded bounds downweighted')
for name,obs,initial_d,initial_h in [
 ('green_plate',{'x':bb1200([549,589,666,640]),'y':bb1200([615,568,737,648])},.12,.012),
 ('yellow_button',{'x':bb1200([611,674,692,737]),'y':bb1200([426,598,504,660])},.075,.04),
 ('green_button',{'x':bb1200([590,633,668,685])},.075,.04)]:
 first=next(iter(obs));b=obs[first];ini=plane(first,[(b[0]+b[2])/2,b[3]])[:2]
 def residual(q):
  return np.r_[np.concatenate([(bbox(k,cylinder(q))-b) for k,b in obs.items()]),(q[3]-initial_h)*700]
 sol=least_squares(residual,np.r_[ini,initial_d,initial_h],bounds=([-2,-2,.025,.002],[2,2,.25,.12]),loss='soft_l1',f_scale=10)
 q=sol.x
 fits[name]=dict(kind='cylinder_enclosed_by_box',params=q.tolist(),center_world=[q[0],q[1],q[3]/2],size_world=[q[2],q[2],q[3]],fit_rms_px=float(np.sqrt(np.mean(residual(q)**2))),bbox_observations={k:v.tolist() for k,v in obs.items()},inference='agent visual silhouette; plate/button height weak prior; hidden boundaries estimated',occlusion='green button largely hidden in +Y; yellow button partly hidden')
print('BASE_WORLD',base.round(4).tolist(),'BOARD_TO_BASE_YAW_DEG',np.degrees(theta))
regions=[]
colors={'green_cube':'#48b85a','red_cube':'#ed6a45','yellow_cube':'#f2cf3c','green_plate':'#9bd528','yellow_button':'#e9b828','green_button':'#139864'}
names={'green_cube':'绿色方块','red_cube':'橙红方块','yellow_cube':'黄色方块','green_plate':'绿色盘子','yellow_button':'黄色按钮','green_button':'绿色按钮'}
for i,(name,f) in enumerate(fits.items()):
 center=to_base(f['center_world'])
 # X/Y cube orientation follows board. The result is an OBB, not a base-aligned AABB.
 reg=dict(id=name,label=names[name],short_id='O'+str(i+1),role='object_candidate',center_m=center.tolist(),size_m=f['size_world'],yaw_deg=float(np.degrees(theta)),color=colors[name],confidence='medium' if 'cube' in name else 'low_to_medium',center_uncertainty_m=[.035,.035,.025],size_uncertainty_m=[.012,.012,.015],sources=['along_x','along_y'] if name!='green_button' else ['along_x'],evidence=f,static_scene=True)
 regions.append(reg)
 print('OBJECT',name,'center',center.round(3).tolist(),'size',np.round(f['size_world'],3).tolist(),'fit_rms',round(f['fit_rms_px'],2))
# Board-coordinate horizontal bounding rectangle of the OBSERVED table, inferred from visible edges.
observed_table=np.array([plane('y',np.array(p)*4.76) for p in [(1133,767),(980,550),(0,850),(0,598)]])
tmin=observed_table.min(0);tmax=observed_table.max(0)
# Use rectangular table-edge direction estimated from the two right corners; clipped left edge is uncertain.
table_center=(tmin+tmax)/2;table_size=tmax-tmin;table_center[2]=-.016;table_size[2]=.032
regions.append(dict(id='observed_table',label='已见孔板桌面',short_id='T',role='support',center_m=to_base(table_center).tolist(),size_m=table_size.tolist(),yaw_deg=float(np.degrees(theta)),color='#697587',confidence='medium',center_uncertainty_m=[.05,.05,.035],size_uncertainty_m=[.1,.1,.02],notes='Left edge clipped in +Y view; rectangular extent is approximate, not complete desk dimensions.'))
# User does not supply ROI: select object cluster plus useful surrounding tabletop automatically.
centers=np.array([x['center_m'] for x in regions if x['role']=='object_candidate'])
footmins=np.array([x['center_m'][:2]-np.max(x['size_m'][:2])/2 for x in regions if x['role']=='object_candidate']).min(0)
footmaxs=np.array([x['center_m'][:2]+np.max(x['size_m'][:2])/2 for x in regions if x['role']=='object_candidate']).max(0)
lo=footmins-[.10,.08];hi=footmaxs+[.10,.10];table_z=float(-base[2])
# Clip inferred task ROI to observed tabletop bounds in board coordinates.
world_lo=np.min([np.array(f['center_world'][:2])-np.array(f['size_world'][:2])/2 for f in fits.values()],axis=0)-[.08,.10]
world_hi=np.max([np.array(f['center_world'][:2])+np.array(f['size_world'][:2])/2 for f in fits.values()],axis=0)+[.10,.10]
world_lo=np.maximum(world_lo,tmin[:2]+.015);world_hi=np.minimum(world_hi,tmax[:2]-.015)
roi_center_world=np.r_[(world_lo+world_hi)/2,.004]
regions.append(dict(id='background_roi',label='重点背景工作区',short_id='W',role='background_roi',center_m=to_base(roi_center_world).tolist(),size_m=[*(world_hi-world_lo),.008],yaw_deg=float(np.degrees(theta)),color='#19bdd0',confidence='medium',center_uncertainty_m=[.06,.06,.03],size_uncertainty_m=[.12,.12,.01],notes='Agent inferred from six object candidates plus table margin, clipped to observed tabletop bounds. Capture ROI, not a collision-free motion volume.'))
regions.append(dict(id='board',label='标定板（辅助物）',short_id='B',role='reference',center_m=to_base([.14,-.09,.002]).tolist(),size_m=[.28,.18,.004],yaw_deg=float(np.degrees(theta)),color='#376bd4',confidence='high_for_board_geometry',center_uncertainty_m=[.03,.03,.02],size_uncertainty_m=[.001,.001,.002],notes='14x9 inferred checker squares, 20 mm; marker edge 15 mm. Robot-base registration is still approximate.'))
regions.append(dict(id='robot_base',label='机械臂基座',short_id='R0',role='robot_current',center_m=[0,0,.085],size_m=[.18,.18,.17],yaw_deg=0,color='#9ca5ad',confidence='low_to_medium',center_uncertainty_m=[.03,.03,.025],size_uncertainty_m=[.025,.025,.04],notes='Visual envelope; origin is estimated mounting-plane center, not factory calibrated base frame.'))
# Apparent corresponding joint centers: coarse visual proxy, not kinematics.
joint_pairs=[((235,695),(582,473)),((230,520),(548,335)),((395,170),(638,112)),((668,418),(434,392)),((778,395),(540,422)),((770,527),(532,581)),((764,620),(534,649))]
joint_world=[tri(a,b) for a,b in joint_pairs];joint_base=[to_base(p) for p in joint_world]
for i,(a,b) in enumerate(zip(joint_base[:-1],joint_base[1:])):
 a=np.array(a);b=np.array(b);pad=.075 if i<4 else .05
 regions.append(dict(id='robot_link_'+str(i+1),label='机械臂当前包络 '+str(i+1),short_id='R'+str(i+1),role='robot_current',center_m=((a+b)/2).tolist(),size_m=(np.abs(a-b)+2*pad).tolist(),yaw_deg=0,color='#a5adb6',confidence='low',center_uncertainty_m=[.06,.06,.06],size_uncertainty_m=[.08,.08,.08],notes='Loose axis-aligned current-pose envelope from visual correspondences; not a URDF or a fixed keepout.'))
regions.append(dict(id='robot_bench',label='基座支撑台局部',short_id='S',role='support',center_m=[-.14,.02,-.035],size_m=[.62,.5,.07],yaw_deg=0,color='#a7a8a9',confidence='low',center_uncertainty_m=[.08,.08,.04],size_uncertainty_m=[.2,.2,.06],notes='Visible local support under robot; cropped outer bounds and under-table volume unknown.'))
# Fixed camera boom above the right/rear of the target workspace.
foot=plane('y',np.array([1000,590])*4.76)
head=tri((586,468),(842,480))
fp=to_base(foot);hp=to_base(head)
blo=np.minimum(fp,hp)-[.07,.065,.025];bhi=np.maximum(fp,hp)+[.07,.065,.05]
regions.append(dict(id='camera_fixture',label='固定相机与支架',short_id='K1',role='keepout',center_m=((blo+bhi)/2).tolist(),size_m=(bhi-blo).tolist(),yaw_deg=0,color='#db4b68',confidence='medium',center_uncertainty_m=[.04,.05,.04],size_uncertainty_m=[.08,.1,.07],notes='Conservative combined box includes articulated boom; not exact mesh.'))
# Table handle/bracket immediately beside fixture, observed at tabletop level.
br=to_base(plane('y',np.array([895,556])*4.76))
regions.append(dict(id='table_bracket',label='桌边固定支架',short_id='K2',role='keepout',center_m=(br+[0,0,.035]).tolist(),size_m=[.06,.06,.09],yaw_deg=0,color='#df6680',confidence='low_to_medium',center_uncertainty_m=[.03,.03,.03],size_uncertainty_m=[.03,.03,.04],notes='Handle/stop/bracket identity uncertain; treated as occupied fixture.'))
# Uncertain cable corridor from fixture toward robot; shown separately from confirmed geometry.
ca=np.minimum(hp,[0,-.05,.17]);cb=np.maximum(hp,[0,-.05,.17])
regions.append(dict(id='cable_unknown',label='线缆与遮挡待核实区',short_id='U1',role='unknown',center_m=((ca+cb)/2).tolist(),size_m=(cb-ca+[.08,.06,.08]).tolist(),yaw_deg=0,color='#bd78b5',confidence='low',center_uncertainty_m=[.08,.08,.08],size_uncertainty_m=[.12,.12,.12],notes='Approximate corridor only; cable sag and unseen routes are not reconstructed.'))
scene=dict(schema_version='test1.scene_boxes.v1',method='agent visual semantics + color components + board-based provisional cameras + geometric fitting',status='coarse_scene_for_review',hardware_execution=False,metric_scale=dict(source='user square_size=20mm and marker_size=15mm; image-supported ChArUco arrangement',pattern_mismatch=True,accuracy='uncertainty not a metrology guarantee'),frame=dict(name='estimated_robot_base',origin='visually estimated mounting center',axes_source='user +X/+Y labels, +Z above tabletop',T_base_board=np.vstack((np.column_stack((R,-R@base)),[0,0,0,1])).tolist(),table_surface_z_m=table_z,origin_uncertainty_m=[.03,.03,.025],direction_fit_disagreement_deg=float(np.degrees(abs(angles[0]-angles[1])))),regions=regions,robot_centerline_m=[p.tolist() for p in joint_base],automatic_selection=dict(objects=list(fits),background='object footprint union plus surrounding table',keepouts=['camera_fixture','table_bracket'],unknown=['cable_unknown','outside_image','behind_gripper','under_table'],lighting_probe='no confidently identified mirror sphere or hemisphere in these views'),capture_budget=dict(status='provisional_design_estimate_not_planned_or_reachability_checked',objects=dict(candidate_stops_range=[240,480],assumption='six candidates, about 40-80 useful viewpoints each before shared-view deduplication'),background=dict(candidate_stops_range=[120,240],assumption='several overlapping view bands over inferred task ROI'),duration='not estimated: current robot and capture timing not measured'),uncertainty_method='Agent-assigned heuristic ranges, not statistically calibrated or guaranteed bounds',notes=['No depth network or SAM3 run in test1.','Color component selection and semantic roles were supplied by the agent from the two images.','True calibration, live robot state, path planning and collision validation remain separate.'])
(out/'scene_boxes.json').write_text(json.dumps(scene,ensure_ascii=False,indent=2))
(out/'object_fit_diagnostics.json').write_text(json.dumps(fits,ensure_ascii=False,indent=2))
print('SCENE_DONE','regions',len(regions),'table_z',table_z,'ROI',lo.tolist(),hi.tolist(),'CAMERA_FIXTURE',fp.round(3).tolist(),hp.round(3).tolist())
