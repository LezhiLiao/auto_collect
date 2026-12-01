from pathlib import Path
import csv,json,hashlib,math,sys,platform
import numpy as np
from scipy.spatial.transform import Rotation
from PIL import Image
from robot_model import Robot,ROOT
out=ROOT/'outputs';plan=json.loads((out/'camera_scan_plan.json').read_text())
k=json.loads((ROOT/'inputs/robot_kinematics.json').read_text())
hand=np.array(plan['handeye_source']['T_parent_camera']);r=Robot()
scene=json.loads((ROOT.parent/'test1/outputs/scene_boxes.json').read_text())
objects={o['id']:o for o in scene['regions'] if o['role']=='object_candidate'}
max_fk=0.;max_hand=0.;max_aim=0.;low_high={}
for v in plan['captures']:
 q=np.array(v['q_rad']);T=np.eye(4)
 for j,angle in zip(k['joints'],q):
  H=np.eye(4);H[:3,:3]=Rotation.from_euler(j['axis'].lower(),angle).as_matrix()
  T=T@j['T_parent_joint']@H@np.linalg.inv(j['T_child_joint'])
 expected=T@hand;actual=np.array(v['T_base_camera'])
 max_fk=max(max_fk,float(np.max(abs(expected-actual))))
 ok,info=r.check(q);assert ok,info
 max_hand=max(max_hand,float(np.max(abs(r.wrist_pose()@hand-r.camera_pose()))))
 delta=np.array(objects[v['target']]['center_m'])-actual[:3,3];delta/=np.linalg.norm(delta)
 aim=np.rad2deg(np.arccos(np.clip(np.dot(delta,actual[:3,2]),-1,1)));max_aim=max(max_aim,float(aim))
 assert np.linalg.norm(actual[:3,:3].T@actual[:3,:3]-np.eye(3))<1e-5
 assert len(v['visible_patches'])>=7
assert max_fk<2e-6,(max_fk,max_hand)
assert max_aim<1.2,max_aim
dense=plan['path_dense'];q=np.array([d['q_rad'] for d in dense])
assert np.isfinite(q).all()
maxstep=float(np.max(abs(np.diff(q,axis=0))));assert maxstep<=.02500001,maxstep
for i in np.linspace(0,len(dense)-1,min(len(dense),100),dtype=int):
 ok,info=r.check(q[i]);assert ok,info
 assert np.linalg.norm(r.camera_pose()[:3,3]-dense[i]['camera_position_m'])<1e-7
for v,index in zip(plan['captures'],plan['capture_dense_indices']):
 assert np.max(abs(q[index]-v['q_rad']))<1e-9
 assert dense[index]['capture_sequence']==v['sequence']
for key,v in plan['coverage'].items():
 assert v['low_views']>0 and v['high_views']>0
 low_distance=min(c['distance_m'] for c in plan['captures'] if c['target']==key and c['elevation_deg']<=25)
 high_distance=min(c['distance_m'] for c in plan['captures'] if c['target']==key and c['elevation_deg']>=60)
 assert low_distance<=.24 and high_distance<=.16,(key,low_distance,high_distance)
 v['nearest_low_distance_m']=low_distance;v['nearest_high_distance_m']=high_distance
 assert v['proxy_sample_coverage']>.95
 low_high[key]={f:v[f] for f in ['capture_views','low_views','high_views','low_close_views','high_close_views','nearest_low_distance_m','nearest_high_distance_m','largest_azimuth_gap_deg']}
for name in ['camera_trajectory_3d.png','object_view_coverage.png']:
 with Image.open(out/name) as im:im.verify()
html=(out/'camera_trajectory.html').read_text()
assert 'plotly.js' in html and '<script src=' not in html
validation=dict(capture_views=len(plan['captures']),dense_path_samples=len(dense),max_direct_chain_camera_transform_error=max_fk,max_wrist_times_handeye_error=max_hand,max_optical_aim_error_deg=max_aim,max_sample_joint_step_rad=maxstep,all_dense_samples_checked_during_route=True,independent_sampled_fk_collision_recheck=100,low_and_high_closeups=low_high,images_decode=True,html_embeds_plotly=True,hardware_execution=False)
(out/'validation.json').write_text(json.dumps(validation,ensure_ascii=False,indent=2))
with (out/'capture_views.csv').open('w',newline='') as f:
 names=['sequence','target','azimuth_deg','elevation_deg','distance_m','height_above_table_m','camera_x_m','camera_y_m','camera_z_m','camera_qx','camera_qy','camera_qz','camera_qw']+['usd_native_q'+str(i)+'_rad' for i in range(6)]
 writer=csv.writer(f);writer.writerow(names)
 for v in plan['captures']:
  T=np.array(v['T_base_camera']);quat=Rotation.from_matrix(T[:3,:3]).as_quat()
  writer.writerow([v[n] for n in names[:5]]+[T[2,3]-scene['frame']['table_surface_z_m']]+T[:3,3].tolist()+quat.tolist()+v['q_rad'])

s=plan['summary'];rows=[]
for key,c in plan['coverage'].items():
 rows.append(f"| {objects[key]['label']} | {c['capture_views']} | {c['low_views']} / {c['middle_views']} / {c['high_views']} | {c['low_close_views']} / {c['high_close_views']} | {c['largest_azimuth_gap_deg']}° |")
readme=f"""# test2：以相机为中心的物体重建轨迹

本次从 test1 的六个自动识别目标出发，读取用户指定项目的真实同款手眼参数与机器人资产，生成离线、连续的相机观察路线。未连接机械臂控制 API、未移动机器人、未拍摄。场景组（移走目标后的背景）另行规划，不在本次物体轨迹内。

## 结果

- 候选方位/仰角/距离组合：{s['candidate_view_groups']}；通过 IK、工具/机器人/环境碰撞与可见性筛选：{s['feasible_view_groups']}。
- 最终拍摄位姿：{s['planned_capture_views']}；未连通选中视点：{s['unconnected']}。
- 连接轨迹检查 {s['path_configuration_samples']} 个关节姿态，相邻采样每个关节变化不超过 0.025 rad。检测阈值 8 mm，是粗模型内的阈值，不是实物保证间隙。
- 相机到目标中心有 0.16 / 0.24 / 0.34 m 距离层；仰角候选 15 / 25 / 40 / 60 / 80°。每 15° 方位保留低、中、高层；另每 30° 优先补充高位近拍。
- 拍摄光心高于桌面 {s['capture_camera_height_above_table_m'][0]*100:.1f}–{s['capture_camera_height_above_table_m'][1]*100:.1f} cm。包括绕行的移动段则为 {s['camera_height_above_table_m'][0]*100:.1f}–{s['camera_height_above_table_m'][1]*100:.1f} cm；图中完整显示移动段。
- 相机移动路程约 {s['camera_path_length_m']:.1f} m；在保持全部拍摄视点的前提下做了有界 2-opt 连接优化，仍优先覆盖，不声称全局最短路或全局最优覆盖，也未做速度/加速度时间参数化。
- 连接方法统计：{s['connections']}。直连失败会尝试高位过渡和 RRT-Connect；不会用未经检查的直线补断点。

| 物体 | 张数 | 低 / 中 / 高 | 16 cm 低 / 高近拍 | 最大方位间隔 |
|---|---:|---:|---:|---:|
{chr(10).join(rows)}

两个按钮的 16 cm 低位候选因夹爪/桌面/目标碰撞等检查未通过，低位最近距离为 24 cm；高位都有 16 cm 近拍。其余四个物体低位、高位都有 16 cm 近拍。近拍距离随物体尺寸与工具限制变化，表中的 16 cm 张数不会把更远视点冒充为同一距离。

覆盖指标基于每物体代理长方体的四侧面和顶面各 9 个点，共 45 个点。六个对象当前都达到 45/45 代理点可见；这是粗模型的指标，不代表真实表面或最终 3DGS 已完整。接触桌面的底面没有可见视线，未计入分母。视点允许局部特写裁切，结合更远视点覆盖全体；不保证每张图都完整容纳目标。

## 手眼与运动学约定

来源：{plan['handeye_source']['source_config']}，父坐标系 wrist_3_link，子坐标系 wrist_color_optical；相机光轴为 +Z。

T_base_camera = T_base_wrist3 × T_wrist3_camera；规划先给相机位姿，再反解 wrist_3_link 目标。不是围绕任意 TCP 画球面。

完整 4×4 手眼矩阵保存在 inputs/handeye.json。平移为约 [-1.390, -78.159, 55.048] mm，旋转使用原矩阵。相机成像检查采用来源 profile 的 640×360、去畸变 render_K，边缘留 20 px；实机采集分辨率/对焦/曝光仍需按相机实际模式配置。

机器人为该项目 USD 的 UR5e + Robotiq + 相机安装件。运动学和网格读取含实例代理。夹爪用关节约束恢复零角张开状态，不把 USD 编辑器中未装配一致的静态摆放当实际几何。每个碰撞网格分别做凸包，避免把安装件之间的空隙填平。CSV/JSON 中关节值是 USD 原生关节坐标，尚未验证到真实控制器的零位/符号映射，不可直接发给控制器。

当前没有实时关节读数；路线首点是规划首个拍摄点，未规划“当前实机姿态→首点”。显示骨架只用于观察姿态，碰撞检查使用实际网格模型。

## 线缆与场景精度

config.yaml 已记录用户保证整个轨迹中线缆不会碰撞、缠绕或被拉紧；全局图 cable_unknown 不作为障碍。原资产 d415_and_cable 是相机与一段线缆的合并包络，无法可靠分割，因此保留该工具包络，以免漏检相机本体。机械臂、自碰撞、夹具、桌面、物体、固定相机支架继续检查。

test1 的机器人基座原点为照片估计，约有 [30,30,25] mm 量级不确定性。当前检查是名义粗模型上的离线筛选，未对全部几何误差做鲁棒验证，也不覆盖图外未建模障碍。8 mm 模型阈值小于基座估计误差，所以本输出是轨迹可视化方案，不是已具备精确实机间隙保证的执行包。

## 文件和复现

- outputs/camera_trajectory_3d.png：完整连续路径、拍摄位置、相机朝向与场景方块。
- outputs/object_view_coverage.png：每个物体的高低近拍视角。
- outputs/camera_trajectory.html：自包含交互 3D 图；可旋转、隐藏图层，滑块查看各拍摄姿态。无需外部 CDN。
- outputs/camera_scan_plan.json：拍摄位姿、相机 4×4 变换、原生关节解、逐段连接及密集轨迹。
- outputs/capture_views.csv：便于检查的拍摄位姿表；不是控制器命令。
- outputs/coverage_report.json、validation.json、run_manifest.json：覆盖、检查与来源。
- inputs/robot_kinematics.json、robot_meshes.npz、robot_scene.xml、model_provenance.json：从源资产导出的模型。
- config.yaml：本实验参数。targets 可以是 all_object_candidates 或目标 ID 列表；默认推断全部对象，无需用户填区域。

服务器环境 /home/pcl/miniconda3/envs/twinaligner/bin/python；运行 scripts/run_offline.py 会重新生成候选、路线和图。修改模型来源或几何后须先运行 scripts/robot_model.py 重建 XML；脚本最后自动调用 scripts/validate_and_document.py 输出检查与文档。不接入任何硬件 API。

场景理解方法已保存至 ../skills/infer-scene-from-global-views/SKILL.md。本实验仍是研究原型；配置是本实验接口，不宣称任意机器人可零配置执行。
"""
(ROOT/'README.md').write_text(readme)
hashes={}
for f in sorted(ROOT.rglob('*')):
 if f.is_file() and f.suffix in ('.py','.yaml','.json','.npz','.xml','.png','.html','.csv','.md') and f.name!='run_manifest.json':
  hashes[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
sources=[Path(plan['handeye_source']['source_config']),ROOT.parent/'test1/outputs/scene_boxes.json']
source_robot=k['source']
if isinstance(source_robot,str):sources.append(Path(source_robot))
source_hashes={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources if f.is_file()}
manifest=dict(hardware_execution=False,python=sys.version,platform=platform.platform(),source_hashes=source_hashes,artifact_hashes=hashes,summary=s,validation=validation)
(out/'run_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
print('VALIDATED',json.dumps(validation,ensure_ascii=False),flush=True)
