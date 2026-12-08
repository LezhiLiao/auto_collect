---
name: calibrate-handeye
description: Acquire bounded small-motion hand-eye samples for an authorized AutoCollect run, or reuse an unchanged validated calibration from the device profile.
---

# AutoCollect calibrate-handeye

输入：device profile、当前实际状态、棋盘规格、相机流及安装版本、任务授权。输出：标定矩阵/单位/坐标方向/样本/验证报告、可用像素区、依赖版本。

已验证标定在安装/相机流等依赖未变时复用。需新标定时，采用设备profile定义的小范围平移/转动模板；用户已开始本任务且小范围手眼在授权范围内，就执行已有例程，不再临时编写一套规划器或重复询问每个点。

一次性核对板格长、实际起点、控制模式/限位、可见板和局部运动空间，调用已验证的局部路径检查。运动范围不是安全证明；动作必须保持有效碰撞和控制器约束。采样数量、激励与误差达到profile的求解条件后结束，不机械要求收完冗余样本。

与[场景粗注册](../register-scene/SKILL.md)并行；发布早期 `calibration_ready` 供草案规划。可执行批次绑定最终验证通过的版本；只重查受变化影响的位姿。持续发样本数/误差/心跳。

180秒阶段预算，失败明确指出板不可见、激励不足或误差，不无限换算法。固定机器人、手动移动未知位姿的板不能重新解单目手眼；已知腕部手眼可桥接外部相机标定。
