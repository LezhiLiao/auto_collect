# 发布前验证

2026-11-16：14 项 unittest 通过；两个 skill 的 quick_validate 通过；scripts/experiments/hardware 的 Python 语法编译通过。

覆盖：手眼已知变换与退化输入、相机/控制帧往返、目标朝向、COLMAP 外参取逆；路径起点、中段碰撞、关节限位、NaN 输入；SSH socket 缺失、master 断开以及每个复用通道禁止新连接回退。测试未连接或移动机器人，也未运行模型推理。

已知边界：历史实验脚本含旧工作区绝对路径，需按 EXPERIMENTS.md 恢复外部依赖；没有在全新机器上宣称一键复现实机采集。图为 AI 辅助方法示意，非原始测量图。自动补采闭环尚未实现。
