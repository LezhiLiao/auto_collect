---
name: capture-background
description: Transition directly from foreground clearance to the preplanned background capture, covering focus and peripheral regions with the selected arm setup.
---

# AutoCollect capture-background

背景规划应已在前景采集期间执行；不是清场后才开始研究采样点。输入：背景已验证批次、用户清场确认、当前实际起点、有效标定与固定场景依赖。

确认物体和标定板已移走并检查受变化影响区域；固定背景未动时复用规划，只验证当前起点连接及变化部分。已授权背景阶段不另发计划审批。

配额为用户指定总张数，默认重点60%、外围40%。外围逐项涵盖include请求，包含全局、高/低位与大倾角。远处黑布深度不可靠时保留RGB和方向观察标签，不伪造米制表面。遥操臂等固定背景是否属于目标由config决定，不把所有机器人形状都当成应删除对象。

双臂按覆盖需要分配拍摄；另一臂走已验证避让姿态，不能只采右臂又声称双臂覆盖。拍摄臂/避让臂属于需要排除的遮挡，配置包含的固定遥操臂属于背景目标，两者分开。

复用前景的持久提交/在线质量流程。完成后停靠、增量审计，明确缺失区域、最终设备状态和数据地址。自动结束采集，不自动启动重建训练。
