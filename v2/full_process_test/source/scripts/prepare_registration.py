from pathlib import Path
import json,sys,hashlib,xml.etree.ElementTree as ET
import numpy as np,mujoco
from scipy.spatial.transform import Rotation
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
ROOT=Path(__file__).resolve().parents[1];V2=ROOT.parent
scene=json.loads((ROOT/'scene/scene_boxes.json').read_text());q0=np.array(json.loads((ROOT/'calibration/sample_000/sample.json').read_text())['cameras']['wrist']['state_after']['q_rad'])
tree=ET.parse(V2/'test2/inputs/robot_scene.xml');xml=tree.getroot();world=xml.find('worldbody');base=world.find("body[@name='base_link']");base.set('quat','0 0 0 1')
for el in list(world):
 if el.tag=='body' and el.get('name','').startswith('envbody_'):world.remove(el)
contact=xml.find('contact')
for el in list(contact):
 if any(el.get(k,'').startswith('envbody_') for k in ['body1','body2']):contact.remove(el)
def fmt(a):return ' '.join(str(float(x)) for x in np.array(a).ravel())
for region in scene['regions']:
 if region['role'] not in ['object_candidate','support','keepout','lighting_probe']:continue
 b=ET.SubElement(world,'body',name='envbody_'+region['id']);quat=Rotation.from_matrix(region['rotation_base_from_box']).as_quat()[[3,0,1,2]]
 ET.SubElement(b,'geom',name='env_'+region['id'],type='box',pos=fmt(region['center_m']),size=fmt(np.array(region['size_m'])/2),quat=fmt(quat),rgba='.5 .6 .7 1')
ET.SubElement(contact,'exclude',body1='base_link',body2='envbody_robot_bench')
ET.indent(xml);model_path=ROOT/'scene/robot_scene.xml';tree.write(model_path,encoding='unicode')
m=mujoco.MjModel.from_xml_path(str(model_path));d=mujoco.MjData(m)
def check(q):
 d.qpos[:]=q;mujoco.mj_forward(m,d);bad=[]
 for c in d.contact[:d.ncon]:
  if c.dist<.008:bad.append({'pair':[mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_GEOM,int(g)) for g in c.geom],'distance_m':float(c.dist)})
 return bad
initial=check(q0);print('CURRENT_MODEL_CONTACTS',initial)
goals=[]
for j in [3,4,5]:
 for sign in [-1,1]:
  q=q0.copy();q[j]+=sign*np.deg2rad(3);goals +=[q.tolist(),q0.tolist()]
prev=q0;path_bad=[];samples=0
for i,goal in enumerate(goals):
 goal=np.array(goal)
 for t in np.linspace(0,1,15):
  q=prev+(goal-prev)*t;bad=check(q);samples+=1
  if bad:path_bad.append({'goal':i,'t':float(t),'bad':bad})
 prev=goal
# Use FK image projection as a conservative current registration visibility check.
kin=json.loads((ROOT/'calibration/controller_kinematics.json').read_text())['kinematics_info']
def fk(q):
 T=np.eye(4)
 for i in range(6):
  th=q[i]+kin['DHtheta'][i];a=kin['DHa'][i];di=kin['DHd'][i];al=kin['DHalpha'][i];c,s=np.cos(th),np.sin(th);ca,sa=np.cos(al),np.sin(al)
  T=T@np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,di],[0,0,0,1]])
 return T
sample=json.loads((ROOT/'calibration/sample_000/sample.json').read_text())['cameras']['wrist'];intr=sample['color_intrinsics'];H=np.array(json.loads((V2/'test2/inputs/handeye.json').read_text())['T_parent_camera']);TB=np.array(json.loads((ROOT/'calibration/registration_initial.json').read_text())['T_base_board_raw'])
# Project observed marker points, not unseen corners; keep a central-marker subset for visibility.
pts=np.array(sample['board']['board_points_m']);vis=[];camera_move=[]
T0=fk(q0)@H
for i,q in enumerate(goals):
 TC=fk(q)@H;CB=np.linalg.inv(TC)@TB;pc=pts@CB[:3,:3].T+CB[:3,3];uv=pc[:,:2]/pc[:,2:]*[intr['fx'],intr['fy']]+[intr['ppx'],intr['ppy']]
 keep=(pc[:,2]>.05)&(uv[:,0]>50)&(uv[:,0]<intr['width']-50)&(uv[:,1]>50)&(uv[:,1]<intr['height']-50)
 vis.append({'goal':i,'visible_marker_corner_count_with_50px_margin':int(keep.sum()),'total_observed_corners':len(pts)});camera_move.append(float(np.linalg.norm(TC[:3,3]-T0[:3,3])))
plan={'phase':'bounded_registration','center_q_rad':q0.tolist(),'goals_q_rad':goals,'amplitude_deg':3,'speed_rad_s':.02,'acceleration_rad_s2':.04,'first_three_joints_fixed':True,'return_to_center_after_each_pose':True,'dense_samples':samples,'initial_model_contacts':initial,'path_failures':path_bad,'visibility':vis,'max_camera_translation_m':max(camera_move),'model_sha256':hashlib.sha256(model_path.read_bytes()).hexdigest(),'scene_sha256':hashlib.sha256((ROOT/'scene/scene_boxes.json').read_bytes()).hexdigest(),'controller_mapping_sha256':hashlib.sha256((ROOT/'calibration/controller_mapping.json').read_bytes()).hexdigest(),'handeye_sha256':hashlib.sha256((V2/'test2/inputs/handeye.json').read_bytes()).hexdigest(),'path_checks_passed':not initial and not path_bad and all(v['visible_marker_corner_count_with_50px_margin']>=40 for v in vis),'geometry_scope':'sampled coarse scene and full supplied tool meshes; current physical images and pose support bounded wrist motion, not full scan approval','hardware_motion_commands_sent':0}
(ROOT/'calibration/registration_motion_plan.json').write_text(json.dumps(plan,indent=2)+'\n')
print('REGISTRATION_PLAN',plan['path_checks_passed'],'SAMPLES',samples,'FAILURES',len(path_bad),'MIN_VISIBLE',min(x['visible_marker_corner_count_with_50px_margin'] for x in vis),'CAMERA_MAX_MOVE_MM',max(camera_move)*1000)
for r in scene['regions']:print('REGION',r['id'],np.round(r['center_m'],3).tolist(),np.round(r['size_m'],3).tolist())
# Diagram: current robot geometry centerline, coarse regions and bounded optical path.
plt.rcParams['font.family']=['WenQuanYi Zen Hei','DejaVu Sans']
fig=plt.figure(figsize=(12,10));ax=fig.add_subplot(111,projection='3d');allpts=[]
for r in scene['regions']:
 c=np.array(r['center_m']);s=np.array(r['size_m'])/2;rot=np.array(r['rotation_base_from_box']);corn=np.array([[i,j,k] for i in [-1,1] for j in [-1,1] for k in [-1,1]])*s@rot.T+c
 faces=[[corn[i] for i in ix] for ix in [[0,1,3,2],[4,5,7,6],[0,1,5,4],[2,3,7,6],[0,2,6,4],[1,3,7,5]]]
 ax.add_collection3d(Poly3DCollection(faces,facecolors=r['color'],edgecolors=r['color'],alpha=.15 if r['role']=='support' else .35,linewidths=.5));ax.text(*c,r['label'],fontsize=8);allpts.extend(corn)
check(q0);jointnames=['base_link','shoulder_link','upper_arm_link','forearm_link','wrist_1_link','wrist_2_link','wrist_3_link']
rp=np.array([d.xpos[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,n)] for n in jointnames]);ax.plot(*rp.T,color='gray',lw=10,alpha=.6,label='当前机械臂')
cam=np.array([(fk(q)@H)[:3,3] for q in [q0.tolist()]+goals]);ax.plot(*cam.T,color='#194ad8',marker='.',label='待执行的小范围配准');allpts.extend(rp);allpts.extend(cam)
for axis,color,label in [(0,'r','X'),(1,'g','Y'),(2,'b','Z')]:
 v=np.eye(3)[axis]*.18;ax.quiver(0,0,0,*v,color=color);ax.text(*v,label)
pts=np.array(allpts);low=pts.min(0)-.05;high=pts.max(0)+.05;ax.set_xlim(low[0],high[0]);ax.set_ylim(low[1],high[1]);ax.set_zlim(min(-.1,low[2]),max(.9,high[2]));ax.set_box_aspect([high[0]-low[0],high[1]-low[1],max(.9,high[2])-min(-.1,low[2])]);ax.set_xlabel('Controller base X (m)');ax.set_ylabel('Y (m)');ax.set_zlabel('Z (m)');ax.view_init(24,-55);ax.set_title('本轮场景与配准范围：单帧初始注册，待多姿态校验');ax.legend();fig.tight_layout();fig.savefig(ROOT/'scene/scene_boxes_3d.png',dpi=160);plt.close(fig)
report={'stage':1,'status':'completed_coarse_scene_and_device_access','objects':scene['automatic_selection']['objects'],'background_capture_views':500,'global_marker_counts':[51,46],'global_board_fit_rms_px':json.loads((ROOT/'scene/board_geometry.json').read_text())['rms_px'],'wrist_board_detected':True,'fixed_board_sufficient':False,'controller_mapping_checked_virtual_poses':13,'coordinate_correction':'USD base to controller base rotation +180 deg around Z; q signs/order unchanged','pending':'multi-pose handeye verification and scene registration','hardware_motion_commands_sent':0}
(ROOT/'reports/stage_1.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
