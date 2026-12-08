---
name: register-scene
description: Build a coarse, scale-registered scene proxy from global images and depth for AutoCollect planning, concurrent with hand-eye acquisition.
---

# AutoCollect register-scene

输入：全局图/方向、原生深度及内参、背景范围、可用标定。输出：带来源与置信度的物体mask/粗包围盒、台面、背景分区、障碍与未知区。

调用已安装、已缓存的SAM分割和深度组件，目标60秒产出可用草案；不先训练3DGS或精修mesh。模型缺失进入一次明确的setup阶段，不把下载时间算成采集已就绪。

优先使用实测RGB-D。单目相对深度要有米制尺度锚点及坐标注册才能用于运动；未知几何标unknown，只能计方向覆盖。候选点可以先在相机系生成，待手眼有效后转base；不能将未注册草案直接执行。

保留每个物体，检查用户expected_count；有歧义一次性问，不让用户手画ROI。背景显式分重点区与外围，include中的桌面、幕布、遥操臂等逐项列出；未看到的区域列缺口，不丢弃。

不为粗规划做毫米级尺寸拟合。落盘artifact并发 `scene_proxy_ready`，触发[覆盖规划](../plan-coverage/SKILL.md)。
