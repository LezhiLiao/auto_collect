---
name: capture-foreground
description: Execute already validated foreground capture batches with online image and coverage checks, while the worker plans background views.
---

# AutoCollect capture-foreground

输入：本任务授权、最终标定、有效批次与coverage契约、当前设备状态。使用已有worker执行，不在采集循环里运行Codex推理/临时重写程序。

完整前景计划验证通过后即开始，启动后台背景规划。速度为用户目标与profile已验证上限的较小值；不能仅修改0.7rad/s忽略设备加速度/停稳策略。原始深度不对齐覆盖，图片与实测pose/内参绑定。

每次取帧校验清晰度、目标可见性、机器人遮挡和RGB-D有效性。完整记录持久保存后按view_id提交，发 `frame_committed` 和 `coverage_updated`；异步写盘有界，丢失数据不计数。

按实际角度更新每物体覆盖。失败图或缺失扇区在当前批次/剩余预算内优先替换已验证候选；重试受次数和时间上限约束。原预算已经包含极端视角，不等用户事后提醒再加100张。不为了凑张数用同一方向替代缺失类别。

完成要求：有效张数、覆盖验收或明确不可达报告、已停靠证据。随后一次清场提示。异常交[supervise-capture](../supervise-capture/SKILL.md)，不要自行重发未知结果动作。
