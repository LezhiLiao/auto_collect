---
name: plan-coverage
description: Allocate per-object angle/azimuth coverage and generate bounded coarse capture batches, including background region quotas and single/dual-arm reachability.
---

# AutoCollect plan-coverage

读取[标准流程](../../references/standard-flow.md)。v3 的 autocollect.coverage 分配配额并验收实际角度；autocollect.planner 生成及独立检查完整轨迹。

前景按每物体50%常规、30%低位、20%大倾角分配；参考角度范围见标准流程。按六个方位扇区检查实际相机光心和视线。plate包含环向低位边缘、cube包含可见侧面，不能把高度层当作倾角覆盖；桌面遮挡底面标不可见。

生成有限候选，每候选最多2个IK种子、每缺口最多3个替代候选。先IK/限位/视区，再粗扫掠碰撞与控制器速度约束；1.5cm位置容差、10°朝向容差用于观察位姿，不降低物理碰撞约束。近邻排序、简单分段连接，只修失败连接，禁止全局高精度样条反复优化。

单臂/双臂共用覆盖契约；双臂优先让可达臂承担缺失扇区，一臂拍摄时另一臂使用已验证避让姿态。禁止通过同时运动假设来隐含双臂互不碰撞。

每20点发布草案预览，全阶段120秒。当前v3执行完整已验证计划，草案不授权运动；已验证首批流式执行尚未接入，不能冒充已实现。计划包含实际起点、连接、退出/停靠段及有效依赖hash；不合格保留明确缺口，不虚报“全覆盖”。背景规划从前景开始即执行，默认重点60%/外围40%，并覆盖用户include区域。

产物：view_id、arm、target、真实角度/扇区、plan_revision、验证批次、覆盖缺口；发 `planning_progress` / `plan_batch_ready`。最后按已接受点再次验收配额，不只查总张数。
