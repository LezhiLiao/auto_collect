# AutoCollect v3

两张带方向的全局图 + 简洁配置，完成手眼/场景注册、前景与背景 RGB-D 采集。普通采集复用已有控制机驱动、URDF/SDK 和用户坐标，不每次重新研究设备。

## 用户入口

[config.example.yaml](config.example.yaml) 是可直接运行的配置模板：

- **user**：单/双臂、已有设备 profile（可选）、控制机、URDF、全局图。
- **options**：前景/背景张数、背景包含的区域及范围、60/40比例、速度、30分钟目标；不改即默认。
- **agent**：展开配置、状态、事件的只读输出位置。矩阵、ROI、位姿、轨迹不要求用户手填。

GUI和CLI使用同一个解析器。原来的展开配置仍兼容；内部参数示例移到 [config.runtime.example.yaml](config.runtime.example.yaml)，不要求日常用户编辑。设备 profile 是仅含 `robot` / `camera` 的 YAML/JSON，在用户选项前合并，profile中的已验证速度上限仍约束用户目标；没有缓存文件时可直接复用已有控制接口，不强迫先编写 profile。

```bash
cd v3
python -m pip install -r requirements.txt
python -m autocollect serve --host 127.0.0.1 --port 8765 --data-dir /absolute/server/run-directory
```

控制台打印访问令牌文件路径；令牌只在本机读取，不进 Git。默认 **DEMO** 是合成数据，不连接硬件。真实模式的“启动”授权已接入 worker 执行本任务范围；默认不重复审阅每个计划，可设置 `require_plan_review: true` 增加显式轨迹审阅。前景结束后的**清场确认始终保留**。

## 固定流程与时间预算

```mermaid
flowchart LR
  A[用户配置与全局图] --> B[启动快路径 目标30秒/上限60秒]
  A --> C[场景粗理解 SAM + 深度]
  B --> D[小范围手眼或复用]
  C --> E[米制注册]
  D --> E
  E --> F[前景粗规划与覆盖验证]
  F --> G[前景采集]
  G --> H[并行背景规划]
  G --> I[停靠 等待用户清场]
  H --> J[背景依赖与实际起点复核]
  I --> J
  J --> K[背景采集 停靠与审计]
```

启动读取一次关节/TCP/模式、现成模型和限位，沿用已确认的坐标和安装，拍少量相机图；正常就继续，只有实际不一致才排查。无额外验证运动，无每轮曝光遍历。控制准备与预检共享60秒预算；场景60秒、手眼180秒、规划目标60秒/上限120秒。无worker认领的任务60秒后明确失败，不永久显示“处理中”。

场景只需物体掩码/粗包围盒、台面、外围背景、粗障碍和未知区域。SAM/深度由已接入视觉handler实现，权重预先缓存；本仓库不下载大模型。用户给定坐标方向直接复用，但方向标注不替代米制深度/外参。无法确定尺度的部分保留草案，不能作为实际运动几何。

30分钟是**600张、已接入设备**的工程目标，记录墙钟、当前阶段耗时和超时状态，尚未经过本版本实机测速。300前景+300背景各10分钟意味着每张平均移动/停稳/取帧/提交≤2秒；清场或设备异常会影响总时间，不隐瞒等待、不通过少拍达标。

## 首轮就包含低位和极端视角

每个物体默认 **50%常规 + 30%低位斜视 + 20%大倾角**；倾角相对世界上方向分别15–45°、50–65°、65–80°，同时检查六个方位扇区。三类分别使用25/15/5cm夹爪最低点到物体顶部间距。六物体300张即每物体25+15+10，不再默认事后补100张。

`autocollect.coverage` 从实际接受的相机光心复核角度及方位；`verify_plan` 再独立检查，不能用候选标签或总数代替覆盖。plate的低位环向视角在原预算内；桌面遮挡底面不承诺可见。在线清晰度/目标遮挡检查与缺口替换仍由capture handler负责，角度配额本身不能证明表面重建质量。

背景按用户 `include` 和可选world三维范围筛选区域，再分配60%重点区/40%外围。区域使用 `kind`（如work_surface/curtain/teleop_arms）或用户指定ID。未观察到的类别记录在 `background_scope.not_observed`，远处未知深度标direction_only，不能冒充已验证几何覆盖。

## 粗规划与真实运动边界

默认位置容差1.5cm、朝向10°，有限候选、最多2个IK种子、近邻排序和有界局部连接修复；保留关节/视区/粗扫掠及独立完整路径核验，不做毫米级全局优化。用户速度目标不超过当前0.7rad/s验证上限，并仍受设备加速度/jerk限制。

每20个接受点发布灰色草案，让GUI提前显示规划进展。**本版本仍等待完整计划独立验证后才执行；未实现已验证批次流式运动。** 草案不是可执行轨迹。背景规划已与前景采集重叠，清场后只重新处理变化依赖和实际入口。

单/双臂选项会进入统一配置和worker。内置数值适配器仍主要面向单臂，真实双臂需要现有的对应数值/设备适配器承担联合几何、拍摄臂和避让臂调度；不能只切换下拉框就驱动一个未接入的新机器人。

## 常驻 worker：采集不等待 LLM 回合

```bash
python -m autocollect worker \
  --run-id RUN_ID \
  --plugin /existing/device_worker.py:create \
  --token-file /absolute/server/run-directory/access.token \
  --execute
```

设备plugin暴露各阶段handlers，使用既有控制接口/SSH transport；常驻worker负责领取任务、1秒心跳和取消通知。设备任务互斥，视觉计算可并行。协议、返回值和停止义务见 [agent协议](skills/collect-real2sim/references/protocol.md)。未提供真实handler就只跑DEMO；没有隐藏的“通用机器人自动控制器”。

未知运动结果不重发。捕获实际中断后复用已有prefix审计/停稳/恢复连接检查，最多一次已核验恢复；碰撞、线缆或保护停机要现场处理，不自动清错。用户Stop撤销继续运动授权。worker失联或阶段超时请求取消，不等于设备实际停止；实测stop_ack才能说明停稳。GUI HTTP重连不允许触发SSH重连。

## GUI 与执行状态使用同一个来源

worker事件统一进入run事件流和activities快照；所有任务都有实时状态，不仅capture回调。页面每秒轮询、最多一个在途请求、3秒HTTP超时；worker心跳过期与页面连接状态分开显示。轨迹显示规划草案/已验证计划，已提交点按view_id变绿，不依赖数组前缀猜测。刷新后从快照恢复计数和计划。

页面提供业务配置表单、前景/背景计数、两阶段规划进度、只读agent状态、阶段耗时、总预算及故障/清场提示。没有另一份agent手写gui_status文件。

## 仓库 skill 与验证

[collect-real2sim](skills/collect-real2sim/SKILL.md) 是入口，包含六个显式阶段skill：手眼、场景注册、覆盖规划、前景采集、背景采集、持续监督。`python install_skill.py` 安装整棵skill及仓库定位文件；维护版本以GitHub源码为准。

```bash
python -m unittest discover -s tests -v
node --check web/app.js
```

测试覆盖配置兼容、六物体角度配额、实际轨迹验证、背景范围、阶段/队列超时、心跳过期、常驻worker并发/取消和HTTP事件。DEMO与单元测试不证明新版本实机半小时完成。物理数据仍按原生RGB-D/实测位姿/哈希契约保存；采集结束不自动训练，不改v2或历史数据。
