# AutoCollect v2

面向静态桌面重建的 agent 采集流程：**两张全局图 + config → 小范围配准 → 确认物体轨迹后采集 → 清场并确认背景轨迹后采集**。最终输出两个独立数据组 `objects` 与 `background`，每组包含 wrist/fixed 相机数据；到采集审计完成为止。

## 当前流程

```mermaid
flowchart LR
    A["1 两张全局图 + config<br/>agent理解目标/工作区/禁区"] --> B["2 小范围多姿态观察<br/>校验手眼 + 当前场景配准"]
    B --> C["3 物体相机轨迹<br/>IK / 限位 / 完整路径检查"]
    C --> U1{"用户确认物体轨迹"}
    U1 --> D["自动停稳采集 objects"]
    D --> E["4 用户移走目标<br/>确认清场并刷新场景"]
    E --> F["背景相机轨迹<br/>同样检查 + 500张预算"]
    F --> U2{"用户确认背景轨迹"}
    U2 --> G["自动采集 background<br/>两组数据审计后结束"]
```

1. **用户输入两张全局图 + config。** 两图视线分别朝基座 ±X、±Y，正负由用户声明。Agent 推断目标、重点操作区、其他背景和禁区，不要求用户手填 ROI 或物体框。
2. **机械臂小范围移动，完成当前配准。** 先读设备和当前状态、核对控制器关节映射，再在已检查的局部范围内多姿态观察。优先验证已有手眼并估计当前场景→Base；若需重标定，检查运动激励和独立误差。
3. **输出物体轨迹，用户确认后自动采集。** 以相机光心规划高低近拍、多方向和多距离视点；检查 IK、工具/自碰撞、全部连接及实时起点，展示 PNG/交互图。确认当前计划版本后采集 objects。
4. **用户移走目标，确认背景轨迹后自动采集。** 清场完成后重新观察场景并规划背景，重点操作区优先，同时覆盖其他已观测桌面和支撑结构。背景当前 **500张**，保留重叠视角。用户确认背景轨迹后采集 background，完成数据审计后结束。

清场信号不是背景轨迹批准，物体批准不适用于背景阶段；计划实质变更后重新展示。详见 [四步流程与确认边界](v2/WORKFLOW.md)、[配置模板](v2/config.example.yaml) 和 [输入说明](docs/INPUTS.md)。

## 已完成的离线验证

| 阶段 | 拍摄位姿 | 独立 IK 成功 | 路径采样检查 | 状态 |
|---|---:|---:|---:|---|
| 物体 | 490 | 490 / 490 | 12,665 | 名义模型内通过 |
| 背景 | 500 | 500 / 500 | 16,140 | 名义模型内通过 |

背景分配：操作区325、其他桌面/支撑台/固定设备155、外围方向20。4个初选点未找到合格连接，已用同区域可连接视点替换。保留拒绝/替换证据，不能把有限搜索失败等同物理不可达。

![Object camera trajectory](docs/figures/v2_object_trajectory.png)
![Background camera trajectory](docs/figures/v2_background_trajectory.png)

这些图是本次**离线模型的实际规划结果**，不是本轮已经采集的照片。粗场景存在厘米级误差；模型检查不等于实机认证。底面、隐藏箱背、未知遮挡深度与固定粗包络内部区域分别报告，不能用张数证明完整重建。验证摘要见 [v2/examples/verified_20261201](v2/examples/verified_20261201/README.md)。

## Skill 与源码

| 能力 | 入口 |
|---|---|
| 双图场景理解 | [infer-scene-from-global-views](v2/skills/infer-scene-from-global-views/SKILL.md) |
| 相机中心规划、IK复核与两阶段确认 | [plan-verified-reconstruction-scan](v2/skills/plan-verified-reconstruction-scan/SKILL.md) |
| 数据与质量审计 | [audit-reconstruction-scan](skills/audit-reconstruction-scan/SKILL.md) |
| 最新双图实验 | [v2/test1](v2/test1/README.md) |
| 最新物体规划 | [v2/test2](v2/test2/README.md) |
| 最新500视点背景规划与双轨迹检查 | [v2/test3](v2/test3/README.md) |
| 历史标定/采集执行代码 | [2026-11-15实验](docs/EXPERIMENTS.md) |

v2 的离线阶段已经验证；当前完整实机流程尚需首次联调：实时设备、控制器关节映射、小范围手眼/场景配准、当前起点连接、限速/停稳与执行器对接。**配置模板和流程规范不代表任意机器人已能开箱即用。** 历史执行脚本不是当前运动授权。详见 [v2复现与当前状态](v2/README.md)。

## 离线检查

```bash
pip install -r requirements.txt
python -m unittest discover -s tests -v
python -m compileall -q scripts experiments hardware v2
```

v2规划实验额外依赖见 [requirements-planning.txt](v2/requirements-planning.txt)。相应图片、当前标定和机器人资产需在服务器提供；仓库不包含原始采集、完整轨迹大文件、模型权重或第三方机器人网格。test1中的图像语义选择和像素观测属于本次场景，不应原样应用到新照片。

## 数据与运行边界

- 两个独立阶段的数据格式见 [v2/OUTPUT_CONTRACT.md](v2/OUTPUT_CONTRACT.md) 和 [真实采集合同](docs/REAL_CAPTURE.md)。每阶段内部的 wrist/fixed 是相机角色，不是两个场景。
- `T_A_B` 将B变到A；光学相机+Z前、+X右、+Y下。wrist_3_link、法兰和controller TCP须明确区分；保存实测状态，计划位姿不能当测量真值。
- 每阶段用户批准与其计划、场景、模型和标定版本对应；实时起点变化使路径失效时重新检查和展示。
- 线缆保证记录在config并提醒用户，保留相机本体、工具和固定障碍检查。
- 服务器端保存持久产物，本机只使用有界RAM缓存。内网只复用一条持久SSH，断线停止，重连前取得用户指示。见 [AGENTS.md](AGENTS.md) 和 [SSH规则](docs/SSH_SESSION.md)。
- 本流程结束于两组采集数据审计，不自动开始3DGS训练。

旧入口和旧方法图作为历史记录保留在 [v1流程](docs/legacy_workflow_v1.md)。仓库保持独立、私有；不会改为公开或发布到TwinAligner主仓库。
