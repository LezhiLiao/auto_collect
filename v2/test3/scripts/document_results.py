from pathlib import Path
import json,hashlib,collections,platform,sys
import numpy as np
from scipy.spatial.transform import Rotation
from PIL import Image
from robot_model import ROOT
out=ROOT/'outputs';plan=json.loads((out/'camera_scan_plan.json').read_text());scene=json.loads((ROOT/'inputs/scene_background.json').read_text());audit=json.loads((out/'combined_ik_validation.json').read_text());targets=json.loads((ROOT/'inputs/background_targets.json').read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
assert len(plan['captures'])==plan['config']['selection']['target_capture_views']==500
assert len({tuple(np.round(np.array(v['T_base_camera']).ravel(),6)) for v in plan['captures']})==500
assert dict(collections.Counter(v['region'] for v in plan['captures']))==plan['config']['selection']['region_capture_targets']
assert audit['background']['plan_sha256']==sha(out/'camera_scan_plan.json')
assert audit['objects']['plan_sha256']==sha(ROOT.parent/'test2/outputs/camera_scan_plan.json')
assert all(audit[k]['independent_ik_failed']==0 and audit[k]['nominal_collision_or_limit_failures']==0 for k in ['objects','background'])
assert audit['objects']['extended_environment_failure_samples']==0
regs=[r for r in scene['regions'] if r['role'] in ['support','keepout']]
blocked={};counts=np.array(plan['patch_view_counts']);region_stats={}
for i,p in enumerate(plan['patches']):
 inside=[]
 for o in regs:
  if 'env_'+o['id']==p['geom']:continue
  v=(np.array(p['position_m'])-o['center_m'])@Rotation.from_euler('z',o.get('yaw_deg',0),degrees=True).as_matrix()
  if np.all(abs(v)<np.array(o['size_m'])/2-1e-5):inside.append(o['id'])
 if inside:blocked[str(i)]=inside
for name,c in plan['coverage'].items():
 ids=[i for i,p in enumerate(plan['patches']) if p['region']==name];exposed=[i for i in ids if str(i) not in blocked]
 region_stats[name]=dict(total_samples=len(ids),seen_samples=int(sum(counts[i]>0 for i in ids)),inside_fixed_proxy_samples=len(ids)-len(exposed),exposed_samples=len(exposed),exposed_samples_seen=int(sum(counts[i]>0 for i in exposed)),unseen_unexplained=[i for i in exposed if counts[i]==0])
views=plan['captures'];sets=[set(v['visible_patches']) for v in views];edges=[set() for _ in views]
for i in range(len(views)):
 for j in range(i):
  common=len(sets[i]&sets[j]);required=max(3,int(np.ceil(.12*min(len(sets[i]),len(sets[j])))))
  if common>=required:edges[i].add(j);edges[j].add(i)
remaining=set(range(len(views)));components=[]
while remaining:
 seed=min(remaining);stack=[seed];component=set()
 while stack:
  i=stack.pop()
  if i in component:continue
  component.add(i);stack.extend(edges[i]-component)
 remaining-=component;components.append(sorted(component))
analysis=dict(plan_sha256=sha(out/'camera_scan_plan.json'),regions=region_stats,inside_fixed_proxy_patches=blocked,unseen_unexplained=[i for i,n in enumerate(counts) if n==0 and str(i) not in blocked],coverage_definition='full proxy denominator retains inside-fixture points; exposed-model coverage reported separately; neither equals real 3D reconstruction completeness',overlap_graph=dict(rule='>=3 shared visible proxy samples and >=12 percent of smaller sample set',components=components,component_sizes=[len(c) for c in components],minimum_visible_known_samples=min(len(x) for x in sets),scope='geometric overlap only; does not guarantee feature matching on textureless or reflective backgrounds'))
(out/'coverage_analysis.json').write_text(json.dumps(analysis,ensure_ascii=False,indent=2))
for name in ['background_trajectory_3d.png','background_coverage.png']:
 with Image.open(out/name) as im:im.verify()
assert '<script src=' not in (out/'background_trajectory.html').read_text()
s=plan['summary'];a=audit['objects'];b=audit['background'];labels=targets['region_labels']
rows='\n'.join(f"| {labels[k]} | {v['seen_samples']}/{v['total_samples']} | {v['inside_fixed_proxy_samples']} | {v['exposed_samples_seen']}/{v['exposed_samples']} |" for k,v in region_stats.items())
text=f"""# test3：背景轨迹 + 两条轨迹 IK 复核

用户要求：优先采集机器人工作/操作区背景，同时覆盖其他桌面、箱体及外围背景，并检查物体和背景两条轨迹的 IK 可达性。本实验为离线规划，没有连接任何硬件控制或采集 API。

背景阶段沿用此前确认的语义：人工移走六个目标物体后，采集空背景。标定板、桌面、支撑台、固定相机及支架保持原位。本实验没有实际移走物体；配置记录的是背景阶段条件。

## 轨迹结果

用户明确指定背景采集500张；保留具有重叠的不同相机位姿，不在初步表面覆盖满足后提前停止。分配为操作区325、其余孔板45、木桌面50、支撑台40、固定相机支架12、桌边支架8、外围方向20。

- {s['candidate_view_groups']} 组候选，{s['feasible_view_groups']} 组通过 IK、碰撞、视野和遮挡筛选。
- 最终 {s['planned_capture_views']} 个拍摄点：操作区 {s['capture_priority_counts'].get('operation_area',0)}，其他已建模表面 {sum(v for k,v in s['capture_priority_counts'].items() if k not in ['operation_area','peripheral_context'])}，外围方向 {s['capture_priority_counts'].get('peripheral_context',0)}。
- 操作区采用分块、多方位、35/55/75° 仰角、28/40/55 cm 候选观察距离；其他表面采用较宽覆盖，并保留专门朝向木桌面和支撑台的视点。
- 拍摄光心高于孔板桌面 {s['capture_camera_height_above_table_m'][0]*100:.1f}–{s['capture_camera_height_above_table_m'][1]*100:.1f} cm；移动段高度 {s['camera_height_above_table_m'][0]*100:.1f}–{s['camera_height_above_table_m'][1]*100:.1f} cm。
- 连通路线约 {s['camera_path_length_m']:.2f} m，{s['path_configuration_samples']} 个关节采样姿态，未连通视点 {s['unconnected']}。采用有界 2-opt 降低移动路程；不声称全局最优。
- 外围视点至少包含 6 个已知表面采样点作为几何配准参照。当前几何重叠图组件大小为 {analysis['overlap_graph']['component_sizes']}；这不证明真实照片一定可完成特征匹配。

初选中有 {len(plan.get('replaced_proposals',[]))} 个视点本身IK可达，但有界连接搜索未找到通过检查的路径；已用同一区域的可连接视点替换，最终500个均连通。候选与替换记录保存在计划JSON，不把搜索失败说成物理不可达。

## 两条轨迹 IK 结果

| 轨迹 | 独立 IK 成功/拍摄位姿 | 检查的路径姿态 | 原模型碰撞/关节限位失败 |
|---|---:|---:|---:|
| 物体 test2 | {a['independent_ik_passed']}/{a['capture_poses']} | {a['dense_path_samples']} | {a['nominal_collision_or_limit_failures']} |
| 背景 test3 | {b['independent_ik_passed']}/{b['capture_poses']} | {b['dense_path_samples']} | {b['nominal_collision_or_limit_failures']} |

不只读取原规划的成功标记：用 USD 原生关节约束直接串联 FK，以 scipy.optimize.least_squares 从扰动初值独立求解每个保存的相机 6D 位姿；对全部密集路径姿态重新检查关节限位、相机 FK 与碰撞。每个关节的相邻采样变化不超过 0.025 rad。

独立数值逆解最大平移残差：物体 {a['max_inverse_position_error_m']:.3g} m，背景 {b['max_inverse_position_error_m']:.3g} m。它们只是同一几何模型内的求解残差，不是实机标定精度。物体路线还在补充木桌面的环境模型中复查，新增碰撞采样数为 {a['extended_environment_failure_samples']}。原 test2 文件没有修改。

## 背景覆盖与缺口

| 区域 | 全部代理点中可见 | 固定包络内部点 | 包络外可见/总点 |
|---|---:|---:|---:|
{rows}

原始覆盖分母保留固定装置包络内部的点，不通过悄悄删点来提高覆盖率。当前未见代理点均被其他固定包络占据；其中操作区存在固定支架粗包络遮挡。实际支架可能比方块稀疏，模型无法证明包络内真实表面可见。coverage_analysis.json 同时记录完整分母、包络内点及包络外覆盖。

这里的箱体背景包括已见机器人支撑箱/台局部。两张原图没有完整确定独立箱体的所有表面；左后方黑色遮盖物身份和深度不确定，后方黑布同样缺少度量深度。为这些区域规划了方向性观察视点，未伪造箱体几何或把它们计入度量表面覆盖。看不见的箱背、箱底及图外背景没有被证明覆盖。

新增木桌面来自原两张照片中可见木纹区域：用 test1 的暂定相机和板坐标，将区域投影到低于孔板表面 32 mm 的平面。来源像素、多边形和假设保存于 inputs/scene_background.json。只对照片支持的木桌面区域计数；碰撞使用它们的保守矩形包络。木桌面外边界、厚度及高度差仍是粗估计。

## 参数与限制

沿用 place_cube_11_23_robust210 的 wrist_3_link → wrist_color_optical 手眼和 UR5e + Robotiq + 相机安装件。T_base_camera = T_base_wrist3 × T_wrist3_camera；相机 +Z 为光轴。可见性使用来源 profile 的 640×360 去畸变内参与 20 px 边界。

用户对线缆的保证及中文提醒已保存在 config.yaml；全局 cable_unknown 不作为障碍。原模型 d415_and_cable 合并碰撞包络仍保留，避免漏检相机本体。

物体与背景分别在正确的场景状态中检查。未读取实机当前关节状态，未规划当前姿态到首点，也未规划跨阶段直接连接。USD 到真实控制器关节零位/符号映射和速度/加速度时间参数化仍未验证。场景/基座有厘米级误差，8 mm 是名义模型检查阈值；采样碰撞通过不等于连续或实机无碰撞保证。

## 输出与复现

- outputs/background_trajectory_3d.png：总轨迹、重点操作区与其他背景。
- outputs/background_coverage.png：完整代理分母下的覆盖与固定包络遮挡点。
- outputs/background_trajectory.html：自包含交互图，支持图层开关和拍摄姿态滑块。
- outputs/camera_scan_plan.json、capture_views.csv：背景相机位姿、USD 原生关节解与连续路径；不是可直接下发的控制器命令。
- outputs/combined_ik_validation.json：物体、背景两条轨迹的复核摘要。
- outputs/objects_ik_validation.json、background_ik_validation.json：逐位姿独立逆解记录。
- outputs/coverage_report.json、coverage_analysis.json：区域覆盖、包络遮挡原因与几何重叠图。
- outputs/run_manifest.json：源模型、计划和产物的 SHA256。

服务器 Python：/home/pcl/miniconda3/envs/twinaligner/bin/python。已有输入时运行 scripts/run_offline.py 生成候选、路线、优化、IK 检查、图和报告。scripts/prepare_background.py 用于重建本实验输入，会重写本实验默认配置，已调整配置时不要重复运行它。

所有持久产物在服务器 v2/test3，本机仅使用有界 RAM 图片预览。复用本任务唯一持久 SSH；断线停止，不自动重连。
"""
(ROOT/'README.md').write_text(text)
inputs=[ROOT/'inputs/scene_background.json',ROOT/'inputs/background_targets.json',ROOT/'inputs/handeye.json',ROOT/'inputs/robot_scene.xml',ROOT/'inputs/robot_scene_objects_extended.xml',ROOT.parent/'test2/outputs/camera_scan_plan.json',ROOT.parent/'test2/inputs/robot_scene.xml']
artifacts={str(f.relative_to(ROOT)):sha(f) for f in ROOT.rglob('*') if f.is_file() and f.suffix in ['.py','.yaml','.json','.xml','.csv','.png','.html','.md'] and f.name!='run_manifest.json'}
manifest=dict(hardware_execution=False,python=sys.version,platform=platform.platform(),input_hashes={str(f):sha(f) for f in inputs},artifact_hashes=artifacts,background_summary=s,ik_summary={k:{n:audit[k][n] for n in ['capture_poses','independent_ik_passed','independent_ik_failed','dense_path_samples','nominal_collision_or_limit_failures']} for k in ['objects','background']},overlap_component_sizes=analysis['overlap_graph']['component_sizes'],all_images_decode=True,html_self_contained=True)
(out/'run_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
print('DOCUMENTED',json.dumps(dict(summary=s,coverage=region_stats,overlap_components=analysis['overlap_graph']['component_sizes'],ik=manifest['ik_summary']),ensure_ascii=False),flush=True)
