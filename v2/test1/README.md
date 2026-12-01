> GitHub保存本实验源码；输入、大型轨迹与采集数据留在服务器。此处结果是既有离线实例，摘要见 [验证结果](../examples/verified_20261201/README.md)。首次实机运行边界见 [四步流程](../WORKFLOW.md)。

# test1 — 已生成双视图粗三维区域

输入：inputs/ 下两张用户新拍照片，观察方向和标定板信息见 inputs/views.yaml。

结果：outputs/scene_boxes.html（可交互），scene_boxes_3d.png，scene_boxes_views.png，source_region_overlay.jpg，scene_boxes.json；详细依据和局限见 outputs/assessment.md。

本次由 agent 视觉推断语义区域，标记板几何与颜色区域辅助定位，没有运行 SAM3/深度网络或机器人控制。标记板实际布局与用户提供的 AprilGrid 配置不一致，详见报告。输出只用于审阅粗几何。

复现已有推断结果（不会运动）：
```bash
cd /data/user/TwinAligner/project/auto_collect/v2/test1
/home/pcl/miniconda3/envs/twinaligner/bin/python scripts/detect_board.py
/home/pcl/miniconda3/envs/twinaligner/bin/python scripts/estimate_board_geometry.py
/home/pcl/miniconda3/envs/twinaligner/bin/python scripts/build_scene_boxes.py
/home/pcl/miniconda3/envs/twinaligner/bin/python scripts/render_scene_boxes.py
```
这些脚本保留本次 agent 对两张图的语义选择/遮挡判断，不能声称任意新图可无人值守复现同等质量。
