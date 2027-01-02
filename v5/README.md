# AutoCollect v5 · AutoRSR-Agent

[UR5e 实测与已知问题](results/README.md) · [时间轴](results/timing.html) · [验收标准](ACCEPTANCE.md) · [角色提示词](prompts/) · [本体接口](../v3/docs/ADAPTER.md)

本版将采集、验收、独立光源观测和静态重建整理为可复用的 Python 工具。跨本体共享输入契约、角色调度、选点算法和验收规则。具体设备的几何、控制接口、可达性、碰撞体、线缆和相机设置由安装适配器提供。发布内容不含现场控制地址、密钥、原始图像、模型、运行授权和第三方资产。

**当前限制**　UR5e 实测的 overview 相机两场均未配准。绿盘与橙色按钮的最大方位缺口超限。仅五件资产通过导出，绿盘未通过。本次保留失败继续诊断，未通过完整双机六件验收。上视估计独立于静态高斯训练。物理参数辨识和演示视频待后续完成。

| 本体 | 发布接口 | 验证范围 |
|---|---|---|
| UR5e | 6 轴、单腕机 | 本地安装专用程序完成一次真实计时；发布的通用接口做了离线测试 |
| Franka | 7 轴、单腕机 | 调度、历史规划与离线工具验证 |
| 越疆双臂 | 每臂 6 轴、公共基座 | 逐臂规划，另一臂作为停车障碍；历史规划与离线工具验证 |

## 离线开始

使用 Linux 和 Python 3.10+，从仓库根目录运行。以下命令仅测试调度和数值工具，不访问设备。输出目录必须全新。

```bash
cd v5
python -m pip install -r requirements.txt
export PYTHONPATH=../v3
python -B -m unittest discover -v
work=$(mktemp -d)
for robot in ur5e franka yuejiang; do
    python -B workflow.py "$robot" --out "$work/$robot"
done
```

示例只生成标记为 demo 的调度事件。实际使用时，可信宿主向 [workflow.run](workflow.py) 注入每个节点一个处理函数和独立验证器。处理函数接收 req、cancel，返回 JSON 证据。宿主持有设备会话、工件存储和超时控制。模型只返回本角色的一次工具请求。执行器必须独立检查授权、计划摘要、控制器起点、当前场景与停止条件。没有可用的驱动、验证器或现场证据时终止，禁止把模拟回执替换为真机回执。每个 GPU 实例使用独立目录，并发资源由宿主分配。

## 工具和阶段

| 模块 | 用法 |
|---|---|
| [协调](workflow.py) | GRAPH 定义角色、依赖及并发。请求包含 run_id、robot、role、tool、inputs 和本角色的 prompt。宿主通过 workflow.prompt_for("coordinator") 读取协调提示词。一次请求对应一个节点，不反复规划。阶段失败触发 cancel，适配器必须实现安全中止 |
| [标定](calibration/) | 通过已验证设备会话采集。每臂成对提供 T_base_ee、T_cam_target、角点和训练/验证角色，调用 run_with_corners 和 verify，保存 verdict.json。长度为米、关节为弧度，T_A_B 表示 B 到 A |
| [感知](perception/) | 输入两张带方向的全局图、任务和区域提示，输出掩膜、可用区域和证据。额外的高位 RGB-D 可用来定位，不能混入训练。固定 overview 和全局照片分开 |
| [选点](adaptive/plan.py) | 用 Bank 和 Planner 对适配器筛选好的候选作物体、背景和一次补拍选择。物体按多视角分散程度选取，近景位置由本体提供。背景按 5×3 网格和外围四区分配。参见 [6/7 轴示例](test_pipeline.py) |
| [数值规划](planning/registered.py) | 接入仓库 v3 数值适配器，独立生成和检查路径。使用实测关节限位与装配模型。若使用 Bank 排序结果，宿主需对该序列另做 IK、连接、轨迹审核。历史回放不能作为控制输入 |
| [采集](capture.py) | 已停稳的双机数据交给 commit。并行保存四张 PNG，最后写 sample.json。缺失完成标记时不得导入。现场设备会话参见 [v3 协议](../v3/docs/AGENT_PROTOCOL.md) |
| [覆盖](adaptive/verify.py) | 仅用训练图，按物体验收。geometry.json 需提供 work_surface.approx_z_m 和 objects 各自的 estimated_center_m、width_m、height_m、coarse_keepout_m、shape 和 OpenCV hue_ranges。颜色规则不适用时替换为验证过的感知适配器 |
| [光照](adaptive/sky_policy.py) | 输入工作区中心、灯平面相对高度、上方向、镜头参数、遮挡与可达候选，执行一次覆盖选点。调用 sky_lines.summarize 拟合直灯带。32 μs 是 UR5e 的实验先验，须核对实际曝光单位和饱和度 |
| [重建](reconstruction/) | 训练图配准固定机，失败则剔除并记录。并行 PGSR 与 TSDF，独立留出评分。前景扫描训练的是含物静态整场。用有物和空场差分提取资产 |
| [导出](derived/) | 记录非有限行与源行号，提取局部高斯、覆盖归因、按平移复合并做训练视角可见性检查。没有材质或动力学验收含义 |
| [判定](gates.py) | 区分正常完成、覆盖失败和诊断继续。可用 [UR5e 证据](results/ur5e.json) 复算 |

## 数据与重建

每个固定腕机安装对应一套输入目录。双臂必须统一世界系并分别处理各自的内参和遮挡。现有重建入口每次使用一套腕机与固定机，不会自动合并异构相机。逐臂配额需在任务总预算内。

- handeye/ 保存 calibration_with_corners.json 与 verdict.json。objects/、background/ 及可选 supplement/ 包含三位编号的停点子目录。
- 每个 sample.json 记录 id、role、phase、arm、q、T_base_ee、unix、wrist、fixed。每台相机记录 color、depth、serial、frame、time_ms、fx、fy、cx、cy、dist、lens、units、depth_aligned_to_color。腕机有 T_base_camera。每个阶段固定传感器身份、内参与响应。RGB 与深度同尺寸，Z16 乘 units 得米。
- 示例按 75/150 停点留出 8/15。自定义时在所有子进程设置同一绝对路径 AUTOCOLLECT_SPLIT，文件格式见 [split.json](profiles/split.json)。不得看结果再换划分。
- 单独的 lighting/NNN/sample.json 使用 role=illumination_only、use_for_reconstruction=false，包含参考曝光 wrist 和 exposures 列表。不可混用布局定位图、补拍和留出停点。
- 训练环境另外需要 Open3D、PyTorch、CUDA 及兼容 PGSR 训练器和光栅化扩展。设置 PGSR_ROOT 为已安装训练器的绝对路径。当前 sampler_copy 依赖实验分支的双路采样代码和深度数据接口，遇到不兼容版本会拒绝。仓库不分发该外部训练器。CPU 测试不覆盖 GPU 全流程。

以下是为已采集数据准备的离线命令。先设定绝对路径 DATA、RUN、REGIONS 和 PGSR_ROOT。每次使用新目录，示例使用两个可用 GPU。训练前需核对清场及覆盖证据。tools 只处理数据，不能代替现场授权。

```bash
python -m adaptive.verify "$DATA/objects" --geometry "$REGIONS" --out "$RUN/coverage.json"
# Check the verdict before submitting either phase.
python -m reconstruction.phase objects --base "$DATA" --out "$RUN/objects" --gpu 0
python -m reconstruction.phase background --base "$DATA" --out "$RUN/background" --gpu 1
python -m reconstruction.geometry --objects "$RUN/objects/scene" --background "$RUN/background/scene" --out "$RUN/changes"
python -m evaluation.label_changes "$RUN/objects/scene" "$RUN/changes" "$REGIONS"
python -m derived.export_assets --run "$RUN" --out "$RUN/finite_assets"
python -m derived.association_report --run "$RUN"
python -m derived.compose_assets --run "$RUN" --assets "$RUN/finite_assets" --out "$RUN/finite_composite" --gpu 0
```

研究流程只复用一个既有服务器传输通道。原始采集和大型资产放服务器，本机临时帧暂存在内存。连接断开时停止远端操作并报告，不自动重连。
