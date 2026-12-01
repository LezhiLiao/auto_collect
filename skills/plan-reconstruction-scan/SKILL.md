---
name: plan-reconstruction-scan
description: Coordinate the current AutoCollect workflow from two global photos and a config, including registration and separately user-confirmed object/background capture plans.
---

# AutoCollect 当前规划入口

使用 [v2规划与检查skill](../../v2/skills/plan-verified-reconstruction-scan/SKILL.md)，并读取 [四步流程](../../v2/WORKFLOW.md) 和 [输入说明](../../docs/INPUTS.md)。

入口已经从旧的单张全局图+Prompt更新为两张带方向的全局图+config。Agent自动选择目标、操作区、其他背景和禁区；完整流程先做当前手眼/场景配准，再分别规划物体和清场背景。

用户必须分别确认当前版本的物体与背景轨迹；清场完成信号不是背景轨迹批准。文档/离线规划请求不授权运动。启动完整流程时已有授权应被保留，不为每个动作重复询问。

当前背景预算500张，允许重叠；不同任务按其config和用户要求调整。源码、验证与执行边界由v2 skill及其引用维护，避免复制旧实验参数成为通用默认。

遵守 [AGENTS.md](../../AGENTS.md) 的唯一持久SSH和服务器存储要求。历史硬件源码存在不等于本轮可直接执行，首次实机运行要完成当前设备、控制器映射、配准和真实起点检查。
