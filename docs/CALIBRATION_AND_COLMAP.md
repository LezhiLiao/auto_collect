# 本轮标定事实与多相机外参

## 本轮第一步究竟获得了什么

本轮复用place_cube_11_23_robust210的已有手眼T_parent_camera，并用8个标定板观测验证局部一致性，估计当前T_base_board / T_base_scene。registration_report明确new_handeye_solved=false；最大板位姿偏差2.003mm/0.368°是样本一致性，不是独立手眼绝对精度认证。

T_base_camera = T_base_parent × T_parent_camera。实际TCP偏置已核对，图像对应实际状态已保存。**标定板在图像中可见并不意味着新手眼已求解**：缺少已有手眼时，要用足够多轴机器人运动和板观测求解，再验证。

固定D435I本轮未获得有效外参，T_base_fixed_camera=null。相机内参、RGB/depth内部外参和相机相对机器人/其他相机的外参是不同量。

## 三台相机能否不事先测外参

可以尝试让COLMAP从同一静态布局的重叠图像中联合估计每张图像的位姿；不要求预先手量相机间外参。需要共同可匹配纹理、充分重叠和有效平移视差，注册进同一个SfM模型后才得到共同坐标系。只有三张大跨度/低纹理图不能保证成功，固定机位的重复帧不增加几何基线。依据：[COLMAP SfM输入与拍摄建议](https://colmap.github.io/tutorial.html#structure-from-motion)。

对于本项目，更合适的后续方案是用大量腕部运动视点建立场景，再把各固定相机的清晰代表帧注册进去；用已有内参作为初值/约束，检查重投影残差、空间分布和跨相机一致性。后者是针对本轮数据的建议，**尚未运行验证**。本轮实际记录的是腕部+固定两台相机，并没有第三台相机数据。

仅凭图像估计的SfM坐标没有自动确定的米制尺度和robot_base基准。可用分布充分的实测腕部相机中心，或标定板的已知三维对应，求Sim(3)对齐；使用多组非共线约束并留出验证观测。只有板格长能约束尺度，不能单独确定机器人基座原点和轴。相机中心对齐由COLMAP的model_aligner支持：[官方说明](https://colmap.github.io/faq.html#geo-registration)。

若固定相机能清楚看到已注册的标定板，也可通过PnP估计T_camera_board，再由T_base_board × inverse(T_camera_board)得到T_base_camera；平面歧义和重投影仍需检查。这通常比依赖无纹理桌面上的跨视角匹配更直接。

物体组和移走物体后的背景组是两个静态布局，应分别重建，或显式屏蔽变化物体后只用固定区域对齐；同时屏蔽移动机械臂/夹爪等非静态内容。不能把两种布局的全部图像当作同一静态场景。三台固定相机若相互刚性连接，可使用rig约束；腕部与固定相机的相对位姿随机器人改变，不能定义为同一个固定rig。COLMAP也支持先自由重建再估计未知rig相对位姿，见 [Rig Support](https://colmap.github.io/rigs.html#unknown-rig-sensor-poses)。

COLMAP可以减少单独测固定相机外参的工作，但不能代替本轮**运动前**的机器人/场景配准与路径检查。这个仓库阶段结束于采集；当前没有宣称COLMAP或3DGS结果已通过验收。
