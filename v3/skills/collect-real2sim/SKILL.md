---
name: collect-real2sim
description: Run the standard AutoCollect v3 robot RGB-D foreground/background workflow, including fast reuse of device information, hand-eye, coarse scene/coverage planning, persistent execution and live GUI supervision. Use for capture pipeline work, not reconstruction training.
---

# AutoCollect v3

定位仓库，读取 config.example.yaml；安装版用 references/repository.json 的 v3_root 定位代码。流程与预算见[标准流程](references/standard-flow.md)，设备接口和事件见[协议](references/protocol.md)。所有阶段skill都随本skill存于GitHub并一起安装，不维护现场私有副本。

用户已给现有驱动、URDF、坐标和安装信息时直接复用，自动生成展开配置；不要先发起长期“设备接入”研究。预检目标30秒、上限60秒。读一次当前关节/TCP/控制模式，曝光抓少量图正常就继续，只有具体不一致才局部排查。已有授权不重复询问；修改代码、发布和DEMO不授权硬件动作。

按显式阶段执行：
1. [小范围手眼/复用](phases/calibrate-handeye/SKILL.md)与[粗场景注册](phases/register-scene/SKILL.md)并行。
2. [粗规划与视角覆盖](phases/plan-coverage/SKILL.md)；常规/低位/极端都包含在首次预算里。
3. [前景采集](phases/capture-foreground/SKILL.md)，同时预规划背景。
4. 已停靠后询问一次清场；确认后[背景采集](phases/capture-background/SKILL.md)，再停靠审计。
5. [监督与恢复](phases/supervise-capture/SKILL.md)全程由持久进程运行，不靠聊天回合轮询。

使用 python -m autocollect worker 启动当前已接入设备plugin；持续心跳/进度和阶段任务由代码执行，模型不逐帧调度。plugin不具备必要接口时明确指出缺项，不把DEMO当成实机证明。用户目标是半小时，报告墙钟和实际阶段耗时；不保证未知设备性能，不通过减少张数达标。

复用每台设备/服务器唯一现有SSH，不自动重连。采集数据/大产物留服务器，本地仅RAM缓冲。真实限位/碰撞/控制器保护保留；角度/位姿不做毫米级全局精修。停止、物理故障和未知运动结果不得盲目恢复。只完成采集，不自动训练。
