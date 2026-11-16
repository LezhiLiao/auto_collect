# AutoCollect

面向静态桌面重建的机器人多视角采集研究项目：输入**全局图与任务 Prompt**，结合棋盘标定、RGB-D / 多视角视频、机器人模型和当前状态，生成相机视点与经过筛选的关节路径，再停稳采集并保存实测位姿。

![AutoCollect workflow](docs/figures/workflow_with_photo_references.png)

> 图为 AI 辅助排版的方法示意，采用真实场景及历史采集照片作为参考，并非原始测量结果或未经修改的证据图。图中的分割、几何和轨迹为示意；自动质量反馈与补采闭环是拟扩展能力。原始记录保留在服务器，不随代码发布。

## 输入

最小任务入口是全局图 + Prompt；**这两项不等于足够执行机器人运动**。还需要标定、米制场景及机器人适配器。完整字段见 [输入说明](docs/INPUTS.md) 和 [任务示例](examples/task.example.json)。

示例 Prompt：
> 重建桌面上的方块、盘子和金属半球；重点覆盖物体及其周围桌面，避开相机支架与线缆，兼顾低位侧视与俯视。报告仍不可见的区域。

**全局图**是外部拍摄的整体场景图片，区别于固定 **overview** 相机和末端 **wrist** 相机。照片用于目标、背景与障碍物语义理解；RGB-D / 多视角视频与标定提供尺度和空间关系。

## 流程

1. **任务与范围**：识别重建物体、重点背景和排除区域，保留图像及 Prompt 来源。
2. **标定与对齐**：棋盘置于腕部相机视野内，多姿态观测；当前实验为 11×8 内角点、10 mm 方格。分别求解 TCP→wrist 和场景→Base。底座或棋盘移动后不能直接沿用旧场景外参；若安装与 TCP 未变，手眼关系可单独验证并保留。
3. **语义与几何**：SAM3 分割目标、重点桌面、支架和线缆；深度 / DA3 多视角重建与标记几何提供空间估计，报告尺度、配准误差、遮挡和未知区域。
4. **可行域**：叠加观察区域、IK、关节限位、机器人/2F-85/腕部相机几何、桌面与障碍物余量。观测桌面多边形不等于完整自由空间；可行位姿集合不等于其中任意连接均可行。
5. **覆盖规划**：多高度、方位、距离和相机朝向；先比较 XYZ 空间和观察方向，再筛选并排序。分别检查实时起点连接、端点和整个关节插值路径；筛选后重新统计覆盖缺口。
6. **采集**：低速到点、连续稳定等待、曝光窗口检查，保存 overview/wrist 的 RGB-D、内参、实际关节/TCP/相机位姿和时间戳。示例加密策略为每段关节路径 1/3、2/3 处额外停稳拍摄。
7. **质量审计**：完整性、清晰度、曝光、深度有效率、时间对应与方向覆盖。当前有审计和人工复核；自动生成补采视点并闭环执行尚未部署。

## 仓库内容与入口

| 内容 | 入口 | 状态 |
|---|---|---|
| 规划 skill | [skills/plan-reconstruction-scan](skills/plan-reconstruction-scan/SKILL.md) | 任务、标定、覆盖及执行边界 |
| 审计 skill | [skills/audit-reconstruction-scan](skills/audit-reconstruction-scan/SKILL.md) | 数据与质量检查 |
| 相机视点生成 | `scripts/plan_views.py` | 可单独运行；输出候选，不是可执行轨迹 |
| 通用关节路径筛选 | `scripts/check_feasible_path.py` | 需提供离线模型 adapter；含起点及中间采样 |
| 手眼求解 | `scripts/calibrate_handeye.py` | 输入已检测的棋盘位姿 |
| 仿真、审计、COLMAP 导出 | `scripts/simulate_scan.py`, `audit_*.py`, `export_colmap.py` | 仿真需要外部 Isaac/场景依赖 |
| 视频语义与几何 | `experiments/20261115/multiview/` | 实验源码：SAM3、DA3、标记对齐与点云融合 |
| 实际可行域与路径规划 | `experiments/20261115/{planning,replan_2f85}/` | 实验源码：场景/模型/原始工作区依赖 |
| 停稳加密采集 | `experiments/20261115/capture/` | 实验执行器与重试逻辑；不默认启动真机 |
| 单连接传输 | `scripts/ssh_session.py`, `hardware/remote_storage.py` | 仅复用已存在的 SSH 控制连接，断线失败退出 |

`experiments/` 保留已构建脚本及来源，**不是安装后即可控制任意机器人的通用执行器**。历史绝对路径、临时文件和外部模型依赖列在 [实验复现说明](docs/EXPERIMENTS.md)。克隆不会下载采集图像、模型权重或第三方机器人资产，也不会建立 SSH 或发送机器人指令。

## 离线快速检查

```bash
python -m venv .venv
. .venv/bin/activate
pip install -r requirements.txt
python scripts/plan_views.py --profile configs/scan_profile.json --output outputs/candidate_plan.json
python -m unittest discover -s tests -v
python -m compileall -q scripts experiments hardware
```

`configs/scan_profile.json` 是既有实验示例，不代表新场景已标定。`scripts/plot_plan.py --help` 查看绘图参数；真实路径筛选用 `scripts/check_feasible_path.py --help`，适配器接口见 [实验说明](docs/EXPERIMENTS.md)。

## 数据与运行约束

数据合同见 [DATA_CONTRACT.md](DATA_CONTRACT.md)；真实/仿真差异见 [真实采集合同](docs/REAL_CAPTURE.md)。`T_A_B` 将 B 坐标变换到 A；长度米，角度弧度，光学相机 +Z 向前、+X 向右、+Y 向下。

- 采集数据与大产物保存在服务器；本机仅有界 RAM 缓存，校验上传成功后释放图像。
- **内网服务器只能复用一条持续 SSH 连接；禁止逐帧/逐命令新连接和自动重连。** 断线后停止远程操作，向用户报告；再次连接需用户明确指示。详见 [AGENTS.md](AGENTS.md)、[连接说明](docs/SSH_SESSION.md)。
- 覆盖范围、方位分区和近似碰撞检查不等于完整表面覆盖或安全认证。隐藏线缆、未知几何、实时布局和工具安装仍须核实。
- 采集数量是计划值；只有运行完成状态和数据校验报告才能证明实际完成。2026-11-15 加密方案目标为每台 331 组 RGB-D，不能将此数直接作为已完成实验结果。

## 维护

此仓库是独立项目，不作为 TwinAligner 的子目录仓库发布。原始运行数据保持在既有服务器目录，参见实验文档。自动补采、完整遮挡/表面评价和便携式真机配置是后续工作；不将它们写成已实现能力。
