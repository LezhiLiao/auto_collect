---
name: supervise-capture
description: Supervise AutoCollect worker health, committed progress, bounded recovery and GUI state independently of the Codex conversation.
---

# AutoCollect supervise-capture

本skill规定监督规则，实际监督必须运行在独立持久进程；只启动一个聊天agent轮询不满足要求。读取[事件与GUI契约](../../references/protocol.md)。

worker每秒心跳；业务提交与心跳分开。GUI显示真实状态、plan_revision、view_id、角度覆盖、最后心跳、等待原因和ETA。3秒无心跳标过期；10秒失联标故障并请求停止，未收到设备stop_ack不能声称已停。

所有事件进入单一reducer并产生state快照；禁止agent另写gui_status.json维护平行状态。HTTP使用command_id/view_id去重，持久保存后才提交索引。事件带seq，页面重连先取快照再续读；不以页面能刷新作为设备健康证据。

超时先查询动作结果和已提交边界，确认停止、依赖未变及恢复连接后，仅恢复未完成段。每阶段最多一次已核验恢复。Stop、未知运动状态、保护停机、碰撞或反复USB掉线不得自动重发/清错；提出具体问题，而非泛泛反复确认。

网络GUI连接可以恢复，设备/服务器SSH只复用现有持久transport；连接断开先报告并等待用户方向，不重连。

记录wall_time、active_time、human_wait、阶段耗时和首帧时间。超时将原因/ETA显示到GUI；停止可选精修，不能静默减量、伪造成功或牺牲控制器保护。终态审计有效RGB-D/位姿/覆盖、实际停靠和资源关闭。
