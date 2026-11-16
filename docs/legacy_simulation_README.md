# 自动重建采集：规划与仿真原型

输入为 overview、任务描述、机器人资产及标定/有尺度场景配置。第一版提前规划多视角，静态物体扫描后清场扫描背景；不自动闭环补拍，不处理底面。真机适配器等待独立控制工程。

- `env/`：用户指定的 `demo/task_script/place_cube_11_14_large_step` 副本。原目录未改动。外部 USD/PLY 与 Isaac 安装仍为依赖。
- `skills/plan-reconstruction-scan/SKILL.md`：视点、标定、规划、仿真工作流。
- `skills/audit-reconstruction-scan/SKILL.md`：数据与质量审计工作流。
- `configs/simulation.yaml`：固定黄色方块与绿色按钮的仿真布局；使用已有尺度坐标，未从拼图估计三维布局。
- `configs/scan_profile.json`：机器人无关的观察目标及光学相机手眼关系。
- `scripts/calibrate_handeye.py`：固定棋盘格多姿态手眼求解及退化检测。输入为已检测棋盘格姿态；未实现图像棋盘格检测或真机标定运动。
- `scripts/plan_views.py`：多方位/高度/roll候选生成，输出仍需 IK/碰撞/可见性筛选。
- `scripts/simulate_scan.py`：Isaac试采，先保存每阶段的往返等待位计划，再使用实际关节驱动，记录合成RGB-D与状态。当前包络碰撞检查是近似检查，不能用于真机安全验收。
- `scripts/export_colmap.py`：用实际相机位姿导出米制 COLMAP 相机模型与图像/深度链接，不使用旧脚本硬编码的手眼参数。
- `scripts/audit_coverage.py`：实际观察方向与目标中心深度一致性检查；这只是可见性代理，不能当作表面覆盖率。
- `scripts/audit_scan.py`：帧完整性、清晰度、曝光、深度有效率诊断。

```bash
python scripts/plan_views.py --profile configs/scan_profile.json --output outputs/candidate_plan.json
python -m unittest discover -s tests -v
CUDA_VISIBLE_DEVICES=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 /tmp/isaacsim6/python.sh scripts/simulate_scan.py --output outputs/new_objects --phase objects --max-views 12
CUDA_VISIBLE_DEVICES=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 /tmp/isaacsim6/python.sh scripts/simulate_scan.py --output outputs/new_background --phase background --targets work_surface --max-views 4
python scripts/audit_scan.py outputs/sample_data_20261114/objects
python scripts/audit_scan.py outputs/sample_data_20261114/background
```

运行输出目录必须不存在，避免覆盖已采数据。Isaac缓存使用 `/tmp`。`T_A_B` 把B坐标变换到A，长度单位米，光学相机 +Z 向前、+X 向右、+Y 向下。配置的控制端为 `wrist_3_link`，不能直接当作真实机器人配置TCP。

当前阶段不应声称完成的能力：图像到有尺度场景的自动估计、精确全几何碰撞认证、任务视域权重优化、目标级遮挡/表面覆盖评价、色卡/镜面球检测、真实传感器标定和曝光同步、自动反馈补拍。仿真目录沿用旧采集布局，但明确标记 `legacy_import_ready: false`，未伪造真实曝光窗口；需要真实执行端接入或单独的仿真导入适配器后才能直接运行旧导入脚本。

原生仿真数据可用 `python scripts/export_colmap.py outputs/pilot_003/objects outputs/pilot_003/objects_colmap` 导出。生成相机模型不等于已训练3DGS；points3D为空，需要从深度初始化或三角化。

试采默认只筛选俯仰≥60°、方位间隔60°、roll=0的子集。`--min-elevation 25 --azimuth-step 30 --all-rolls --max-views 100` 可检查更密、更低角度的候选；此扩展参数组合尚未完成实测，不能把默认试采当成完整资产覆盖。

已验证样例：[`outputs/sample_data_20261114`](outputs/sample_data_20261114)，12组物体、4组工作板背景、7组背景参考。`preview.jpg` 为抽样预览，`result.json` 列出限制，`motion_report.json`/`coverage_report.json` 提供证据。箱体路线曾触发未停稳中止，默认完整扫描仍可能中止；以上分阶段命令对应实际跑通的子集。所有目录为仿真试采，不能作为一次拍全或真机安全验收。
