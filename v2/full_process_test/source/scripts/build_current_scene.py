from pathlib import Path
import sys,json,math,cv2,numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
ROOT=Path(__file__).resolve().parents[1];V2=ROOT.parent;out=ROOT/'scene'
kin=json.loads((ROOT/'calibration/controller_kinematics.json').read_text())
queries=json.loads((ROOT/'calibration/controller_fk_queries.json').read_text())
source=json.loads((V2/'test2/inputs/robot_kinematics.json').read_text())
def pose(x):
 t=np.eye(4);t[:3,:3]=Rotation.from_rotvec(x[3:]).as_matrix();t[:3,3]=x[:3];return t
def dh_fk(q):
 t=np.eye(4);k=kin['kinematics_info']
 for i in range(6):
  theta=q[i]+k['DHtheta'][i];a=k['DHa'][i];d=k['DHd'][i];alpha=k['DHalpha'][i]
  c,s=np.cos(theta),np.sin(theta);ca,sa=np.cos(alpha),np.sin(alpha)
  t=t@np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1]])
 return t
B=np.diag([-1.,-1.,1.,1.])
def source_fk(q):
 t=B.copy()
 for j,a in zip(source['joints'],q):
  z=np.eye(4);z[:3,:3]=Rotation.from_euler('z',a).as_matrix();t=t@j['T_parent_joint']@z@np.linalg.inv(j['T_child_joint'])
 return t
checks=[]
for q,p in zip(queries['qs'],queries['flange_poses']):
 actual=pose(p);dh=dh_fk(q);approx=source_fk(q)
 checks.append({'q_rad':q,'DH_vs_controller_translation_m':float(np.linalg.norm(dh[:3,3]-actual[:3,3])),'DH_vs_controller_rotation_deg':float(np.degrees(Rotation.from_matrix(dh[:3,:3].T@actual[:3,:3]).magnitude())),'mesh_model_vs_controller_translation_m':float(np.linalg.norm(approx[:3,3]-actual[:3,3])),'mesh_model_vs_controller_rotation_deg':float(np.degrees(Rotation.from_matrix(approx[:3,:3].T@actual[:3,:3]).magnitude()))})
print('MAPPING_MAX_DH_MM',max(x['DH_vs_controller_translation_m'] for x in checks)*1000)
assert max(x['DH_vs_controller_translation_m'] for x in checks)<.00001
assert max(x['DH_vs_controller_rotation_deg'] for x in checks)<.001
assert max(x['mesh_model_vs_controller_translation_m'] for x in checks)<.004
assert max(x['mesh_model_vs_controller_rotation_deg'] for x in checks)<.5
mapping={'status':'checked_with_13_controller_queries_no_motion','q_model_equals_q_controller':True,'T_controller_base_model_base':B.tolist(),'active_tcp_offset':queries['tcp_offset'],'camera_fk_method':'factory calibrated DH flange FK times user supplied handeye; USD wrist_3 frame agrees with flange within recorded model errors','collision_model_source':'existing articulated USD mesh with base rotation corrected; geometry tolerance must include model discrepancy','checks':checks}
(ROOT/'calibration/controller_mapping.json').write_text(json.dumps(mapping,indent=2)+'\n')
sample=json.loads((ROOT/'calibration/sample_000/sample.json').read_text())['cameras']['wrist']
hand=np.array(json.loads((V2/'test2/inputs/handeye.json').read_text())['T_parent_camera'])
Tbasecamera=dh_fk(sample['state_after']['q_rad'])@hand
Tbaseboardraw=Tbasecamera@sample['board']['T_camera_board_raw']
flip=np.diag([1,-1,-1,1]);T=Tbaseboardraw@flip
(ROOT/'calibration/registration_initial.json').write_text(json.dumps({'status':'initial_single_pose_not_yet_multi_pose_verified','T_base_board_raw':Tbaseboardraw.tolist(),'T_base_board_up':T.tolist(),'T_base_camera':Tbasecamera.tolist(),'method':'live calibrated robot DH, existing handeye, observed ChArUco'},indent=2)+'\n')
cams={k:json.loads((out/('camera_'+k+'.json')).read_text()) for k in ['x','y']}
P={k:np.array(c['K'])@np.column_stack((c['R_world_to_camera'],c['t_world_to_camera'])) for k,c in cams.items()}
def project(k,xyz):
 a=np.column_stack((xyz,np.ones(len(xyz))))@P[k].T;return a[:,:2]/a[:,2:]
def plane(k,uv,z=0):
 pp=P[k];h=pp[:,[0,1,3]].copy();h[:,2]+=pp[:,2]*z;v=np.linalg.inv(h)@np.r_[uv,1.];return np.r_[v[:2]/v[2],z]
def tobase(p):return np.array(p)@T[:3,:3].T+T[:3,3]
def cube(q):
 x,y,s=q;return np.array([[x+dx*s/2,y+dy*s/2,z] for dx in [-1,1] for dy in [-1,1] for z in [0,s]])
def cyl(q):
 x,y,d,h=q;a=np.arange(64)*2*np.pi/64;return np.array([[x+d/2*np.cos(v),y+d/2*np.sin(v),z] for z in [0,h] for v in a])
def bbox(k,pts):
 a=project(k,pts);return np.r_[a.min(0),a.max(0)]
def cb(k,color,index):
 b=cams[k]['color_components'][color][index]['bbox'];return np.array([b[0],b[1],b[0]+b[2],b[1]+b[3]],float)
def manual(v):return np.array(v,float)*np.array([5712/1400,4284/1050,5712/1400,4284/1050])
fits={}
for name,color,ix,iy in [('green_cube','green',1,1),('red_cube','red',1,1),('yellow_cube','yellow',0,0)]:
 obs={'x':cb('x',color,ix),'y':cb('y',color,iy)};bb=obs['y'];ini=plane('y',[(bb[0]+bb[2])/2,bb[3]])[:2]
 def res(q):return np.concatenate([bbox(k,cube(q))-b for k,b in obs.items()])
 sol=least_squares(res,np.r_[ini,.05],bounds=([-2,-2,.015],[2,2,.15]),loss='soft_l1',f_scale=10);q=sol.x
 fits[name]={'center_board_m':[q[0],q[1],q[2]/2],'size_m':[q[2]]*3,'rms_px':float(np.sqrt(np.mean(res(q)**2))),'observations':{k:b.tolist() for k,b in obs.items()},'method':'new-image agent-selected color components, upright cube proxy'}
for name,obs,diam,height in [
 ('green_plate',{'y':cb('y','green',0)},.12,.012),
 ('green_button',{'y':manual([646,716,746,800])},.075,.04),
 ('yellow_button',{'y':manual([514,843,616,963])},.075,.045)]:
 key=next(iter(obs));bb=obs[key];ini=plane(key,[(bb[0]+bb[2])/2,bb[3]])[:2]
 def res(q):return np.r_[np.concatenate([bbox(k,cyl(q))-b for k,b in obs.items()]),(q[3]-height)*1000]
 sol=least_squares(res,np.r_[ini,diam,height],bounds=([-2,-2,.025,.002],[2,2,.25,.12]),loss='soft_l1',f_scale=10);q=sol.x
 fits[name]={'center_board_m':[q[0],q[1],q[3]/2],'size_m':[q[2],q[2],q[3]],'rms_px':float(np.sqrt(np.mean(res(q)**2))),'observations':{k:b.tolist() for k,b in obs.items()},'method':'new-image agent silhouette; height weak prior; opposite view occlusion'}
regions=[]
colors={'green_cube':'#48b85a','red_cube':'#ed6a45','yellow_cube':'#f2cf3c','green_plate':'#9bd528','yellow_button':'#e9b828','green_button':'#139864'}
labels={'green_cube':'绿色方块','red_cube':'橙红方块','yellow_cube':'黄色方块','green_plate':'绿色盘子','yellow_button':'黄色按钮','green_button':'绿色按钮'}
def add(name,label,role,center,size,color,notes,board=True):
 C=tobase(center) if board else np.asarray(center)
 reg={'id':name,'label':label,'role':role,'center_m':C.tolist(),'size_m':list(size),'rotation_base_from_box':T[:3,:3].tolist() if board else np.eye(3).tolist(),'yaw_deg':float(np.degrees(np.arctan2(T[1,0],T[0,0]))) if board else 0,'color':color,'notes':notes}
 regions.append(reg);return reg
for n,f in fits.items():
 r=add(n,labels[n],'object_candidate',f['center_board_m'],f['size_m'],colors[n],f['method']);r['evidence']=f;r['center_uncertainty_m']=[.025,.025,.02];r['size_uncertainty_m']=[.015,.015,.015]
# Board-frame support extent from visible boundaries. It is a conservative local slab.
uv=np.array([[0,.73],[.99,.61],[.99,.88],[0,1.]])*[5712,4284]
poly=np.array([plane('y',p) for p in uv]);lo=poly.min(0);hi=poly.max(0)
add('observed_table','孔板桌面','support',np.r_[(lo[:2]+hi[:2])/2,-.025],np.r_[hi[:2]-lo[:2],.05],'#75818d','Approximate observed support slab; image-cropped outer boundaries uncertain.')
fl=np.min([np.array(f['center_board_m'][:2])-np.array(f['size_m'][:2])/2 for f in fits.values()],axis=0)-.08
fh=np.max([np.array(f['center_board_m'][:2])+np.array(f['size_m'][:2])/2 for f in fits.values()],axis=0)+.08
fl=np.maximum(fl,lo[:2]+.01);fh=np.minimum(fh,hi[:2]-.01)
add('background_roi','重点操作区背景','background_roi',np.r_[(fl+fh)/2,.004],np.r_[fh-fl,.008],'#19bdd0','Object cluster and surrounding observed tabletop, automatically selected.')
add('board','标定板','reference',[.14,-.09,.002],[.28,.18,.004],'#376bd4','14 x 9 squares; 20 mm square / 15 mm marker; not an object target.')
probe=plane('y',np.array([653,866])*[5712/1400,4284/1050]);probe[2]=.015
add('lighting_probe','60mm金属半球','lighting_probe',probe,[.06,.06,.03],'#c5c7c9','Diameter measured by user; position provisional from photo; calibration/lighting helper, not a target asset.')
add('robot_bench','机械臂支撑台局部','support',[.0,.0,-.05],[.65,.65,.1],'#aaaeb2','Visible local base support; coarse extent.',board=False)
# Triangulate observed fixed-camera head across the new photographs.
px=np.array([.505,.453])*[5712,4284];py=np.array([.736,.572])*[5712,4284]
a=cv2.triangulatePoints(P['x'],P['y'],px.reshape(2,1),py.reshape(2,1));head=(a[:3]/a[3]).ravel()
foot=plane('y',np.array([.945,.667])*[5712,4284]);corn=np.array([tobase(head),tobase(foot)])
lower=corn.min(0)-[.07,.07,.035];upper=corn.max(0)+[.07,.07,.05]
add('camera_fixture','固定相机与支架','keepout',(lower+upper)/2,upper-lower,'#db4b68','Conservative coarse boom box; new image correspondences.',board=False)
br=plane('y',np.array([.811,.654])*[5712,4284]);br[2]=.035
add('table_bracket','桌面固定支架','keepout',br,[.09,.06,.10],'#df6680','Image-inferred bracket envelope.')
# Wooden desktop adjacent to the optical table, represented only where observed.
woodpoly=np.array([plane('x',np.array(p)*[5712,4284]) for p in [[.625,.535],[.81,.53],[1.,.97],[.87,1.]]])
wl=woodpoly.min(0);wh=woodpoly.max(0)
add('wood_table','邻接木桌面','support',np.r_[(wl[:2]+wh[:2])/2,-.022],np.r_[wh[:2]-wl[:2],.04],'#ad855a','Provisional tabletop extrapolation; boundary uncertainty retained.')
scene={'schema_version':'full_process_test.scene.v1','status':'coarse_scene_initial_live_registration_pending_multi_pose_check','frame':{'name':'controller_robot_base','T_base_board_up':T.tolist(),'table_surface_z_m':float(T[2,3])},'regions':regions,'automatic_selection':{'objects':list(fits),'background':'operation workspace, other observed tables/supports, peripheral direction views','helper_objects':['board','lighting_probe'],'keepouts':['camera_fixture','table_bracket'],'unknown':['behind_drape','under_table','occluded_back_faces','cropped_table_boundaries']},'camera_fixture_diagnostics':{'head_board_m':head.tolist(),'foot_board_m':foot.tolist()},'capture_budget':{'objects':'auto after IK and coverage','background':500},'cables_clear':True,'hardware_motion_commands_sent':0,'method':'agent semantics, new-image marker/colour observations, provisional two-photo cameras, current stationary wrist board registration; no SAM3/depth model inference'}
for r in regions:assert np.isfinite(r['center_m']).all() and np.all(np.array(r['size_m'])>0),r['id']
(out/'scene_boxes.json').write_text(json.dumps(scene,ensure_ascii=False,indent=2)+'\n')
print('OBJECTS',[(n,np.round(f['size_m'],3).tolist(),round(f['rms_px'],2)) for n,f in fits.items()])
print('SCENE_REGION_COUNT',len(regions),'FRAME',scene['frame'])
print('FIXTURE_HEAD_BOARD',head.tolist(),'TABLE_SIZE', (hi-lo).tolist())
print('MAPPING_MODEL_MAX_MM_DEG',max(x['mesh_model_vs_controller_translation_m'] for x in checks)*1000,max(x['mesh_model_vs_controller_rotation_deg'] for x in checks))
