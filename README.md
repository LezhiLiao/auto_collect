# AutoCollect v5

[跨本体工具和运行说明](v5/README.md) · [智能体提示词](v5/prompts/) · [验收标准](v5/ACCEPTANCE.md) · [UR5e 计时与问题记录](v5/results/README.md)

UR5e 实机诊断完成。两场 overview 均未配准，绿盘与橙钮未通过方位覆盖验收。Franka 与越疆完成离线流程验证。真机运行需要独立配置本体适配器。

---

# AutoCollect v3

历史版本：[v3 GUI、配置和agent流程](v3/README.md)。支持5/15/25cm物体层、60/40背景配额、3–5分钟规划预算、两种控制配置、0.7rad/s上限、独立轨迹审核与采集中断交互。

```bash
cd v3
python -m pip install -r requirements.txt
python -m autocollect serve --data-dir /absolute/server/run-directory
```

默认DEMO不会连接硬件；实机由附着agent对接当前控制后端。测试、GUI和实机边界见[v3验证记录](v3/docs/VALIDATION.md)，可复用[skill](v3/skills/collect-real2sim/SKILL.md)。

---

## 历史 v2 实机流程

# AutoCollect v2

**两张全局图 + 简短config → 小范围手眼校验/场景配准 → 确认后采集物体 → 清场并确认后采集背景 → 停车审计。**

本轮完整实机测试已完成：UR5e + 腕部D405 + 固定D435I，物体452、背景300个拍摄位姿/相机，合计 **1504张RGB + 1504张原始深度PNG**。持久数据保存在服务器，Git包含流程、技能、实测摘要、预览和执行源码快照。

```mermaid
flowchart LR
    A["两张全局图 + config"] --> B["agent推断区域"]
    B --> C["局部观察：验证已有手眼 / 配准场景"]
    C --> D["物体轨迹与完整路径检查"]
    D --> E{"用户确认"}
    E --> F["停稳采集 objects"]
    F --> G["停车、用户移走目标、核对场景"]
    G --> H["背景300视点与路径检查"]
    H --> I{"用户确认"}
    I --> J["停稳采集 background"]
    J --> K["停车、数据审计、结束"]
```

| 入口 | 内容 |
|---|---|
| [确认后的完整流程](v2/WORKFLOW.md) | 阶段、确认点、最终运动约束、恢复边界 |
| [最小配置](v2/config.example.yaml) | 两图方向、设备、尺寸、300张背景、40mm余量、速度和线缆保证 |
| [本轮完整测试](v2/full_process_test/README.md) | 实测结果、各阶段源码、实际版本和故障记录 |
| [手眼与COLMAP说明](docs/CALIBRATION_AND_COLMAP.md) | 旧手眼验证与新标定的区别；多相机外参估计及米制对齐 |
| [双图场景技能](v2/skills/infer-scene-from-global-views/SKILL.md) | agent推断目标/工作区/禁区 |
| [规划与采集技能](v2/skills/plan-verified-reconstruction-scan/SKILL.md) | 相机中心规划、路径复核、两阶段采集与审计 |
| [数据约定](v2/OUTPUT_CONTRACT.md) | objects/background独立布局，内部wrist/fixed两路 |

![本轮背景300视点](docs/figures/full_process_background_300.png)

本轮初始手眼来自已有标定，标定板用于现场验证与场景注册；**没有新求解手眼，固定相机外参仍未标定**。最终策略包含40mm名义间隙、奇异性筛选、限速、未取模腕部转角预算和连续停稳检测；它们不等同于物理安全认证，也不追溯覆盖早期旧策略采集段。

目前已验证上述安装的一次完整agent协作运行。不是任意config的一键通用驱动；归档脚本依赖本轮输入、模型和设备环境。测试/发布不会连接或移动硬件。原始图片、机器人网格和大轨迹留服务器。

## 离线验证

```bash
pip install -r requirements.txt
python -m unittest discover -s tests -v
python -m compileall -q scripts experiments hardware v2
python scripts/validate_publication.py
```

规划额外依赖见 [v2/requirements-planning.txt](v2/requirements-planning.txt)。只对源码做编译和静态验证；不要导入归档设备脚本做冒烟测试，部分脚本在顶层连接设备。

[T_A_B坐标约定和数据结构](v2/OUTPUT_CONTRACT.md) 保留实测状态及标定有效性。全流程只用一条持久SSH，断线停止且不自动重连；设备侧只用有界RAM，见 [SSH规则](docs/SSH_SESSION.md)。采集完成不自动启动3DGS。

此前490物体/500背景离线计划保留在 [历史验证](v2/examples/verified_20261201/README.md)，不代表本轮实拍张数；[v1流程](docs/legacy_workflow_v1.md) 保留溯源。仓库保持原独立私有设置。
