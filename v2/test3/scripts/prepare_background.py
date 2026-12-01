from pathlib import Path
import json,copy,math,itertools,yaml,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from matplotlib.path import Path as PolyPath
V2=Path(__file__).resolve().parents[2];ROOT=V2/'test3'
for n in ['scripts','inputs','outputs']:(ROOT/n).mkdir(parents=True,exist_ok=True)
source=json.loads((V2/'test1/outputs/scene_boxes.json').read_text())
scene=copy.deepcopy(source);scene['schema_version']='test3.background_scene.v1'
scene['regions']=[o for o in scene['regions'] if o['role']!='object_candidate']
scene['removed_objects']=[o['id'] for o in source['regions'] if o['role']=='object_candidate']
scene['stage_assumption']='All six task objects removed by operator; static board and fixtures remain. No physical action performed.'
T=np.array(scene['frame']['T_base_board']);polys=[]
evidence=[('x',[(805,520),(995,520),(1199,660),(1199,899),(1040,899)]),('y',[(0,870),(1100,810),(1199,875),(1199,899),(0,899)])]
for k,uvs in evidence:
 c=json.loads((V2/'test1/outputs'/('camera_'+k+'.json')).read_text())
 P=np.array(c['K'])@np.column_stack((c['R_world_to_camera'],c['t_world_to_camera']))
 H=P[:,[0,1,3]].copy();H[:,2]-=P[:,2]*.032
 poly=[]
 for uv in uvs:
  a=np.linalg.inv(H)@np.r_[np.array(uv)*4.76,1];b=np.r_[a[:2]/a[2],-.032]
  poly.append((T[:3,:3]@b+T[:3,3]).tolist())
 polys.append(dict(view=k,vertices_m=poly,source_pixels_at_width_1200=uvs))
pts=np.concatenate([p['vertices_m'] for p in polys]);local=(pts-T[:3,3])@T[:3,:3];lo=local.min(0);hi=local.max(0)
center=(lo+hi)/2;center[2]-=.02
wood=dict(id='wood_table',label='木桌面已见区域',short_id='W2',role='support',center_m=(T[:3,:3]@center+T[:3,3]).tolist(),size_m=[*(hi-lo)[:2],.04],yaw_deg=source['regions'][0]['yaw_deg'],color='#c49b66',confidence='low_to_medium',center_uncertainty_m=[.10,.10,.04],size_uncertainty_m=[.20,.20,.04],notes='Visible wood polygons projected to plane 32 mm below hole-board top; underside thickness 40 mm is conservative nominal proxy, not measured complete table.')
scene['regions'].append(wood);scene['wood_surface_evidence']=polys
scene['unknown_background']=['Black drape and covered object in rear-left photo; identity and depth unresolved','Out-of-frame desk/box backs and undersides']
(ROOT/'inputs/scene_background.json').write_text(json.dumps(scene,ensure_ascii=False,indent=2))
for name in ['handeye.json','robot_kinematics.json','robot_meshes.npz']:
 dest=ROOT/'inputs'/name
 if not dest.exists():dest.symlink_to(Path('../../test2/inputs')/name)
s=(V2/'test2/scripts/robot_model.py').read_text().replace("ROOT.parent/'test1/outputs/scene_boxes.json'","ROOT/'inputs/scene_background.json'").replace("model='test2_ur5e_offline'","model='test3_background_ur5e_offline'").replace("def __init__(self):","def __init__(self,model_path=None):").replace("p=ROOT/'inputs/robot_scene.xml'\n  if not p.exists():build()","p=Path(model_path) if model_path else ROOT/'inputs/robot_scene.xml'\n  if not p.exists():build()")
(ROOT/'scripts/robot_model.py').write_text(s)
cfg=dict(scene='inputs/scene_background.json',handeye='inputs/handeye.json',hardware_execution=False,scene_stage='objects_removed',objective='prioritize_operation_background_then_observed_surroundings',cables=yaml.safe_load((V2/'test2/config.yaml').read_text())['cables'],constraints=dict(minimum_model_clearance_m=.008,edge_joint_step_rad=.025,live_start_state_available=False,joint_command_mapping_to_real_controller='not_validated'),sampling=dict(roll_deg=[0,180,90,270],focus_distances_m=[.28,.40,.55],secondary_distances_m=[.40,.55],focus_elevations_deg=[35,55,75],secondary_elevations_deg=[35,65],azimuth_step_deg=45),selection=dict(max_surface_views=200,max_context_views=24,context_min_known_surface_samples=6,focus_weight=5,secondary_weight=1,focus_direction_bins=6,secondary_direction_bins=3),context=dict(geometry='photo direction hints, depth unresolved; not counted as measured surface coverage',include=['rear-left covered object / possible box','rear drape','right peripheral background']))
cfg['selection'].update({'target_capture_views': 500, 'max_surface_views': 480, 'retain_overlapping_views': True, 'budget_source': 'explicit user request: background 500 images', 'region_capture_targets': {'operation_area': 325, 'observed_table': 45, 'wood_table': 50, 'robot_bench': 40, 'camera_fixture': 12, 'table_bracket': 8, 'peripheral_context': 20}})
(ROOT/'config.yaml').write_text(yaml.safe_dump(cfg,allow_unicode=True,sort_keys=False))
regs={o['id']:o for o in scene['regions']}
def rot(o):return Rotation.from_euler('z',o.get('yaw_deg',0),degrees=True).as_matrix()
def inside(o,p):
 a=(np.asarray(p)-o['center_m'])@rot(o);return np.all(abs(a[...,:2])<=np.array(o['size_m'][:2])/2+.00001,axis=-1)
patches=[]
def add(pos,normal,region,geom):patches.append(dict(position_m=np.asarray(pos).tolist(),normal=np.asarray(normal).tolist(),region=region,geom='env_'+geom))
for key,step in [('observed_table',.04),('wood_table',.065),('robot_bench',.065)]:
 o=regs[key];R=rot(o);sx,sy,sz=o['size_m']
 for x in np.linspace(-sx/2+.015,sx/2-.015,max(3,math.ceil(sx/step))):
  for y in np.linspace(-sy/2+.015,sy/2-.015,max(3,math.ceil(sy/step))):
   pos=R@np.array([x,y,sz/2])+o['center_m']
   if key=='wood_table':
    if not any(PolyPath(np.array(v['vertices_m'])[:,:2]).contains_point(pos[:2]) for v in polys):continue
    if inside(regs['observed_table'],pos):continue
   if key=='robot_bench' and np.linalg.norm(pos[:2])<.14:continue
   region='operation_area' if key=='observed_table' and inside(regs['background_roi'],pos) else key
   add(pos,[0,0,1],region,key)
# Observable support-box sides and fixed hardware: omit underside.
for key in ['robot_bench','camera_fixture','table_bracket']:
 o=regs[key];R=rot(o)
 for axis,sign in [(0,-1),(0,1),(1,-1),(1,1)]+([] if key=='robot_bench' else [(2,1)]):
  for a,b in itertools.product([-.32,0,.32],repeat=2):
   other=[j for j in range(3) if j!=axis];local=np.zeros(3);normal=np.zeros(3)
   local[axis]=sign*o['size_m'][axis]/2;normal[axis]=sign
   local[other[0]]=a*o['size_m'][other[0]];local[other[1]]=b*o['size_m'][other[1]]
   add(R@local+o['center_m'],R@normal,key,key)
anchors=[]
for key,region,nx,ny in [('background_roi','operation_area',2,3),('observed_table','observed_table',2,4),('robot_bench','robot_bench',2,2)]:
 o=regs[key];R=rot(o)
 for a,b in itertools.product(np.linspace(-.3,.3,nx),np.linspace(-.33,.33,ny)):
  pos=R@np.array([o['size_m'][0]*a,o['size_m'][1]*b,o['size_m'][2]/2])+o['center_m']
  if key=='background_roi':pos[2]=source['frame']['table_surface_z_m']
  if key=='observed_table' and inside(regs['background_roi'],pos):continue
  anchors.append(dict(region=region,position_m=pos.tolist(),id=region+'_'+str(len(anchors))))
woodpts=np.array([p['position_m'] for p in patches if p['region']=='wood_table'])
# Farthest-point sampling, based only on observed wood polygons.
chosen=[int(np.argmin(np.linalg.norm(woodpts-woodpts.mean(0),axis=1)))]
while len(chosen)<min(6,len(woodpts)):
 d=np.min(np.linalg.norm(woodpts[:,None,:]-woodpts[chosen][None,:,:],axis=2),axis=1);chosen.append(int(np.argmax(d)))
for i in chosen:anchors.append(dict(region='wood_table',position_m=woodpts[i].tolist(),id='wood_'+str(i)))
for key in ['camera_fixture','table_bracket']:
 anchors.append(dict(region=key,position_m=regs[key]['center_m'],id=key))
targets=dict(patches=patches,anchors=anchors,region_labels={'operation_area':'重点操作区','observed_table':'其余孔板桌面','wood_table':'外围木桌面','robot_bench':'支撑箱/台已见表面','camera_fixture':'固定相机支架','table_bracket':'桌边支架'},context_aims=[dict(id='rear_left_context',label='左后方遮挡物/箱体方向',aim_m=[-.55,.20,.25]),dict(id='rear_context',label='后方黑布背景方向',aim_m=[0,.50,.38]),dict(id='right_context',label='右侧外围背景方向',aim_m=[.70,-.25,.30])],context_depth_status='aim points are directional priors, not reconstructed object positions')
(ROOT/'inputs/background_targets.json').write_text(json.dumps(targets,ensure_ascii=False,indent=2))
import sys;sys.path.insert(0,str(ROOT/'scripts'));from robot_model import build
build()
tree=ET.parse(ROOT/'inputs/robot_scene.xml');world=tree.getroot().find('worldbody');old=ET.parse(V2/'test2/inputs/robot_scene.xml').getroot().find('worldbody')
for body in old.findall('body'):
 if body.get('name') in ['envbody_'+n for n in scene['removed_objects']]:world.append(copy.deepcopy(body))
ET.indent(tree);tree.write(ROOT/'inputs/robot_scene_objects_extended.xml',encoding='unicode')
print('SETUP_DONE',dict(patches=len(patches),anchors=len(anchors),removed=scene['removed_objects'],wood=wood),flush=True)
