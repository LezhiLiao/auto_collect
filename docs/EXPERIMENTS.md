> 当前完整实机结果：物体452、背景300视点/相机。见 [full_process_test](../v2/full_process_test/README.md)。 以下保留历史实验。

> 最新四步流程与2026-12-01离线规划见 [v2](../v2/README.md)；本文保留2026-11-15的历史执行/标定来源。

# 2026-11-15 实验源码与复现边界

服务器原始根目录：`/data/user/TwinAligner/project/auto_collect/demo/261115`。原始 RGB-D、视频、点云、轨迹和模型权重不发布到 Git；代码来源见 `experiments/20261115/source_manifest.json`。

## 源码索引

- `multiview/detect_boards.py`, `calibrate_video.py`：棋盘检测与视频相机几何。
- `multiview/segment_video.py`, `refine_support.py`：SAM3 分割及人工复核修正。
- `multiview/run_da3.py`, `align_reconstruction.py`, `triangulate_support.py`, `fuse_scene.py`：多视角深度、尺度对齐、独立三角化与融合。
- `multiview/register_marker_board.py`, `build_current_scene.py`：从当前标记观测更新场景→Base。旧坐标产物保留溯源但不用于当前控制。
- `planning/plan_video.py`：候选相机位姿、IK 分支、目标取景、近似碰撞筛选与路径连接。
- `replan_2f85/gripper_model.py`, `check_model.py`, `planning_utils.py`：2F-85 工具包络、修正支架点云、整段采样检查。
- `replan_2f85/build_staged_route.py`：从暂存候选连接拍摄位姿；初始退出是否通过单独标记，不能把 staging 后可行当作 live entry 通过。
- `capture/build_dense_scan.py`, `run_dense_scan.py`：1/3、2/3 加密与停稳采集；`test_dense_settle.py` 验证有限重试和漂移停止。
- `calibration/`：本机标定、模型和旧包络代码。旧包络及旧路径不能代替最新实机配置。

## 依赖与限制

实验源码保留原运行环境的绝对路径及 `/dev/shm` 临时布局，目的为可追溯维护，不是假装一键复现。运行前应在独立工作区恢复输入并将路径配置化，禁止为了满足硬编码路径覆盖现有数据。

需要原控制工作区的 `auto_recons/replay_capture.py`、`gello` RealSense 记录模块、UR RTDE，MuJoCo Menagerie UR5e/2F-85 资产，SAM3 源码与权重、DA3 源码与权重，以及服务端各阶段产物。大模型和第三方资产使用各自许可证。Isaac 仿真依赖原 `env/` 与外部 USD/PLY，代码仓库不复制完整运行环境。

发布版执行器导入仓库的 `hardware/remote_storage.py`，要求已存在的 SSH 控制套接字；不能再从旧工作区意外导入逐帧新建连接的 uploader。默认示例不启动机器人；只有重新完成实时检查并由用户授权后才执行。

## 通用路径检查适配器

`scripts/check_feasible_path.py` 接受 `--adapter /path/model.py --plan plan.json --output report.json`。适配器提供 `check(q_rad) -> (bool, reason, detail)`，且仅加载离线几何；禁止在 import 或 check 中连接/移动硬件。

plan 包含 `start_q_rad`、`joint_limits_rad`（每关节 min/max）、`waypoints`（每项 q_rad）。检查器包含实际起点、所有端点和最大步长限制的关节插值，保留最早失败位置；`sampled_model_pass` 不等于真机安全认证，始终不自动置 `real_execution_ready=true`。可用此接口包裹实验 `check_model.check`，但必须先恢复它的模型和场景依赖。

已观察到的差异：新规划相机 XY 跨度接近历史遥操，但整体更高、低位近距离视角少。包围盒跨度和拍摄张数都不能替代表面覆盖评价。自动补采尚未部署。
