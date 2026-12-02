# v2：已完成实机验证的双阶段采集

从 [WORKFLOW.md](WORKFLOW.md) 和 [config.example.yaml](config.example.yaml) 开始。两张全局图及少量配置由用户提供；agent理解区域并规划，物体与背景分别确认后采集。

最新 [full_process_test](full_process_test/README.md) 已完成物体452、背景300个视点/相机，共3008个PNG；源代码、报告和故障经验随本次发布保存。原始RGB-D、网格、大计划和运行状态仍在服务器。它是特定UR5e/RealSense安装的实测案例，不是通用的一键执行器。

[场景理解skill](skills/infer-scene-from-global-views/SKILL.md) 与 [规划采集skill](skills/plan-verified-reconstruction-scan/SKILL.md) 保存当前流程。[输入](INPUT_CONTRACT.md) 和 [输出](OUTPUT_CONTRACT.md) 约定区分用户事实、自动推断、实测状态与未知标定。

test1/test2/test3以及examples/verified_20261201保留早期离线实验：490物体/500背景不是本轮实拍数量，其历史余量算法不能用于当前运动审批。模型、输入与代码哈希需按新场景重新生成。离线历史脚本仍依赖原实验目录及外部资产；不应为满足硬编码路径覆盖已有运行。

完整测试的源码归档说明列明阶段对应脚本和外部依赖。验证只做编译、单元测试和发布清单检查；禁止在验证时导入或运行硬件脚本。用户授权新一轮实机任务后，才按当前流程建立独立运行目录、复查模型/设备、展示并确认新计划。
