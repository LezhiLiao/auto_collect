# full_process_test：完整实机采集已完成

本轮于2026-12-02 UTC完成（任务开始于12-01）。设备为UR5e、腕部D405、固定D435I。对象/背景是两个布局，两相机是每个布局内的流。

| 结果 | 物体 | 背景 |
|---|---:|---:|
| 每台相机拍摄位姿 | 452 | 300 |
| 两台相机RGB | 904 | 600 |
| 两台相机原始depth | 904 | 600 |
| 实测状态行 | 452 | 300 |

总计3008个PNG，索引、文件名、数量、大小与状态对应审计通过；写入时已验证SHA256及PNG形状/类型。最终机械臂停车、NORMAL、无运行程序。见 [完成报告](collection_summary.json)。捕获按1280×720/15fps配置；深度是原始未对齐uint16光学Z，保留每路内参/畸变/深度比例及depth-to-color变换；两相机没有硬件同步。

腕部外参是已有手眼的局部验证结果，非新标定；固定相机外参为null。见 [局部验证摘要](registration_summary.json) 和 [标定说明](../../docs/CALIBRATION_AND_COLMAP.md)。报告中的计划/实测位姿偏差只衡量跟踪，不是独立绝对精度。

## 实际执行版本和规划证据

物体452帧分为原始27、bounded_v2的251、最终bounded_v4的174。最后174帧使用40mm/native-GJK策略；不能把该策略说成全452帧均已采用。近关节装配阈值及模型误差边界见 [WORKFLOW](../WORKFLOW.md)。

![物体最后174个剩余视点；不是全452帧轨迹](../../docs/figures/full_process_objects_remaining174.png)

[物体最后174帧检查](objects_remaining174_audit.json)；[native GJK独立距离验证](native_distance_validation_40mm.json)。

背景由500候选减为300，操作区195、其他桌面27、木桌30、机器人台24、相机固定结构7、支架5、外围12。保留覆盖代理的已见范围/多方向计数，不能以张数代替真实重建质量。

![背景300视点](../../docs/figures/full_process_background_300.png)

[300张检查](background_300_audit.json)、[预算缩减记录](background_budget_reduction.json)。图在执行前生成；执行时仅更新实测起点连接与清场来源，实际完整计划SHA记录于检查报告。用户额外移走金属半球，模型据当前图像去掉该障碍，其余固定结构未改变；物体阶段有半球，背景阶段没有。

## 保存的源码与复现边界

[source_manifest.json](source_manifest.json)逐文件保存SHA256；source下为服务器原文件的逐字节快照：

- source/device_io/device_bridge.py：初始设备接入、标定板观察与局部配准适配器。
- source/device_io/scan_bridge_v4.py：最终RAM设备适配器，有限URScript运动、RTDE状态、停稳、转角限制及错误上下文。
- source/scripts/run_object_capture.py：公共RGB-D写入/校验及早期对象执行；run_remaining_capture_v4.py为最终续采；run_background_capture.py为动态预算背景执行。
- source/scripts/prepare_registration.py、build_current_scene.py：本轮配准路径与场景构建。
- source/planning/objects、objects_v2：本轮早期已执行路径的来源；历史检查策略不符合后来新增的全部约束，不能直接重用为新批准。
- source/planning/objects_v4：最终剩余物体路径；source/planning/background_v4、background_300：500候选来源、300视点选择与完整路径检查。
- source/scripts/validate_controller_*、validate_native_distance_40mm.py、audit_completed_collection.py：控制器、碰撞距离与落盘结果核对。

这些是**特定运行的维护/溯源源码**，不是通用安装入口；保留原路径、安装地址和依赖。部分模块在顶层初始化RTDE/USB或写文件，禁止import作测试。运行需要本轮calibration/scene/inputs、第三方机器人网格、运动策略和阶段批准文件，且这些历史批准不能用于新任务。不要为满足硬编码路径覆盖现有数据。新任务在独立运行目录中按当前WORKFLOW适配并重新检查。

服务器原始目录full_process_test保留全部RGB-D、计划、快照、原始报告和日志；Git不存原始采集、模型或大型HTML。背景执行器遇已有states.jsonl会拒绝，尚无通用自动续采。物体恢复由已完成帧审计及重新连接实测起点实现。人工介入和故障见 [INTERVENTIONS](INTERVENTIONS.md)。
