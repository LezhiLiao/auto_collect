from pathlib import Path
import json,copy,itertools,math,shutil,xml.etree.ElementTree as ET,yaml
import numpy as np
R=Path('/data/user/TwinAligner/project/auto_collect/v2/full_process_test');D=R/'planning/background';OLD=R.parent/'test3'
for n in ['scripts','inputs','outputs']:(D/n).mkdir(parents=True,exist_ok=True)
scene=json.loads((R/'scene/scene_boxes.json').read_text());removed=[o['id'] for o in scene['regions'] if o['role']=='object_candidate'];scene['regions']=[o for o in scene['regions'] if o['role']!='object_candidate'];scene['removed_objects']=removed;scene['stage_assumption']='Provisional background after user removes six task objects; physical removal not confirmed. Board, metal hemisphere and static fixtures remain.'
(D/'inputs/scene_background.json').write_text(json.dumps(scene,ensure_ascii=False,indent=2))
for n in ['robot_kinematics.json','robot_meshes.npz','handeye.json','controller_kinematics.json']:
 p=D/'inputs'/n
 if not p.exists():p.symlink_to(R/'planning/objects_v2/inputs'/n)
p=D/'inputs/motion_policy.json'
if not p.exists():p.symlink_to(R/'device_io/motion_policy.json')
for n in ['robot_model.py','safe_robot_model.py']:shutil.copyfile(R/'planning/objects_v2/scripts'/n,D/'scripts'/n)
tree=ET.parse(R/'planning/objects/inputs/robot_scene.xml')
for parent in tree.iter():
 for child in list(parent):
  if child.tag=='geom' and child.get('name') in ['env_'+n for n in removed]:parent.remove(child)
tree.write(D/'inputs/robot_scene.xml',encoding='unicode')
p=json.loads((R/'planning/objects_v2/outputs/execution_plan.json').read_text());(D/'inputs/live_start.json').write_text(json.dumps({'q_rad':p['parking_q_rad'],'source':'predicted object phase zero-winding parking; verify against actual at phase transition','measured':False}))
cfg=yaml.safe_load((OLD/'config.yaml').read_text());cfg['constraints'].update(edge_joint_step_rad=.005,joint_command_mapping_to_real_controller='verified',live_start_state_available=False);cfg['sampling']['azimuth_step_deg']=30;cfg['motion_policy']='inputs/motion_policy.json';cfg['scene_stage']='provisional_objects_removed_not_yet_confirmed';(D/'config.yaml').write_text(yaml.safe_dump(cfg,allow_unicode=True,sort_keys=False))
regs={o['id']:o for o in scene['regions']}
def rot(o):return np.array(o['rotation_base_from_box'])
def inside(o,pos):
 local=(np.array(pos)-o['center_m'])@rot(o);return np.all(abs(local[:2])<=np.array(o['size_m'][:2])/2+.00001)
patches=[]
def add(pos,normal,region,geom):patches.append({'position_m':np.asarray(pos).tolist(),'normal':np.asarray(normal).tolist(),'region':region,'geom':'env_'+geom})
for key,step in [('observed_table',.04),('wood_table',.065),('robot_bench',.065)]:
 o=regs[key];Q=rot(o);sx,sy,sz=o['size_m']
 for x,y in itertools.product(np.linspace(-sx/2+.015,sx/2-.015,max(3,math.ceil(sx/step))),np.linspace(-sy/2+.015,sy/2-.015,max(3,math.ceil(sy/step)))):
  pos=Q@np.array([x,y,sz/2])+o['center_m']
  if key=='wood_table' and inside(regs['observed_table'],pos):continue
  if key=='robot_bench' and np.linalg.norm(pos[:2])<.14:continue
  region='operation_area' if key=='observed_table' and inside(regs['background_roi'],pos) else key
  add(pos,Q[:,2],region,key)
for key in ['robot_bench','camera_fixture','table_bracket']:
 o=regs[key];Q=rot(o)
 for axis,sign in [(0,-1),(0,1),(1,-1),(1,1)]+([] if key=='robot_bench' else [(2,1)]):
  for a,b in itertools.product([-.32,0,.32],repeat=2):
   other=[j for j in range(3) if j!=axis];local=np.zeros(3);normal=np.zeros(3);local[axis]=sign*o['size_m'][axis]/2;normal[axis]=sign;local[other[0]]=a*o['size_m'][other[0]];local[other[1]]=b*o['size_m'][other[1]];add(Q@local+o['center_m'],Q@normal,key,key)
anchors=[]
for key,region,nx,ny in [('background_roi','operation_area',3,3),('observed_table','observed_table',2,5),('robot_bench','robot_bench',2,2)]:
 o=regs[key];Q=rot(o)
 for a,b in itertools.product(np.linspace(-.3,.3,nx),np.linspace(-.33,.33,ny)):
  pos=Q@np.array([o['size_m'][0]*a,o['size_m'][1]*b,o['size_m'][2]/2])+o['center_m']
  if key=='background_roi':
   table=regs['observed_table'];normal=rot(table)[:,2];top=np.array(table['center_m'])+normal*table['size_m'][2]/2;pos=pos-normal*np.dot(pos-top,normal)
  if key=='observed_table' and inside(regs['background_roi'],pos):continue
  anchors.append({'region':region,'position_m':pos.tolist(),'id':region+'_'+str(len(anchors))})
wood=np.array([p['position_m'] for p in patches if p['region']=='wood_table']);selected=[int(np.argmin(np.linalg.norm(wood-wood.mean(0),axis=1)))]
while len(selected)<min(6,len(wood)):
 dist=np.min(np.linalg.norm(wood[:,None,:]-wood[selected][None,:,:],axis=2),axis=1);selected.append(int(np.argmax(dist)))
for i in selected:anchors.append({'region':'wood_table','position_m':wood[i].tolist(),'id':'wood_'+str(i)})
for key in ['camera_fixture','table_bracket']:anchors.append({'region':key,'position_m':regs[key]['center_m'],'id':key})
targets={'patches':patches,'anchors':anchors,'region_labels':{'operation_area':'重点操作区','observed_table':'其余孔板桌面','wood_table':'外围木桌面','robot_bench':'支撑箱/台表面代理','camera_fixture':'固定相机支架','table_bracket':'桌边支架'},'context_aims':[{'id':'rear_left_context','label':'左后方外围背景方向','aim_m':[-.55,.20,.25]},{'id':'rear_context','label':'后方背景方向','aim_m':[0,.50,.38]},{'id':'right_context','label':'右侧背景方向','aim_m':[.70,-.25,.30]}],'context_depth_status':'directional priors only, not reconstructed surfaces; coarse box surface coverage is geometric prediction'}
(D/'inputs/background_targets.json').write_text(json.dumps(targets,ensure_ascii=False,indent=2))
s=(OLD/'scripts/generate_candidates.py').read_text().replace('from robot_model import Robot,ROOT','from safe_robot_model import Robot,ROOT').replace('(uv[:,0]>20)&(uv[:,0]<620)&(uv[:,1]>20)&(uv[:,1]<340)','(uv[:,0]>40)&(uv[:,0]<1240)&(uv[:,1]>40)&(uv[:,1]<680)')
s=s.replace("base_seeds=[[-1.4,-1.8,1.9,-1.7,-1.55,0],[-1.4,-1.6,-1.8,1.7,1.55,0],[1.4,-1.8,1.9,-1.7,-1.55,0]]", "base_seeds=[json.loads((ROOT/'inputs/live_start.json').read_text())['q_rad'],[1.4,-1.8,1.9,-1.7,-1.55,0],[1.8,-1.5,1.6,-1.7,-1.3,0]]")
s=s.replace('attempts+=1;q,diag=r.ik(desired,seed,maxiter=70)','seed=np.clip(np.array(seed),r.limits[:,0]+.003,r.limits[:,1]-.003);attempts+=1;q,diag=r.ik(desired,seed,maxiter=70)')
s=s.replace('opt>r.limits[j,0]+.002','opt>r.limits[j,0]+.001').replace('opt<r.limits[j,1]-.002','opt<r.limits[j,1]-.001')
(D/'scripts/generate_candidates.py').write_text(s)
print('BACKGROUND_SETUP',len(patches),'PATCHES',len(anchors),'ANCHORS',flush=True)
