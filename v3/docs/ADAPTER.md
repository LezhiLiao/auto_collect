# 数值规划与控制接口

规划器只调用不触碰设备的数值adapter。`robot.adapter` 是绝对路径 `file.py:factory`；factory接收完整config。

必须提供：

- `initial_q`, `lower`, `upper`：当前核对的本机关节坐标/有限转角预算，数组长度一致。
- `identity()`：模型、手眼、资产和代码身份；必须包含用到的外部文件哈希。规划器另绑定adapter文件哈希和内部检查实现。
- `ik(T_base_camera, seed, position_tolerance_m, orientation_tolerance_rad)` → q或None。
- `fk(q)` → T_base_camera。`sigma(q)` →按0.4m尺度归一化Jacobian的最小奇异值。
- `gripper_min_z_at_camera(T)`：仅真实夹爪碰撞组件的最低Z；相机、支架另做碰撞检查。
- `check(q, scene, clearance_m)` →(bool,reason)：整机、自碰、工具、相机、支架、固定环境及关节预算。不得网络连接或移动机器人。
- `geometry_verified`：来自当前控制器FK、真实夹爪和相机支架核对证据。一个用户勾选或型号名称不构成证明。
- 可选 `preview(q)` 返回links点序列和分组件collision_boxes，GUI点击观测点后显示。

`autocollect/urdf_adapter.py:create` 支持URDF mesh/box/sphere/cylinder与fixed/revolute/prismatic链、SRDF Adjacent/Never、显式记录的装配例外间隙、camera/tool附加件。安装 `requirements-urdf.txt`，用户提供合法资产；不下载或发布第三方网格。

```yaml
robot:
  urdf_dir: /path/to/assets
  urdf_file: arm.urdf
  adapter: /path/to/v3/autocollect/urdf_adapter.py:create
  base_link: base
  flange_link: flange
  active_joints: [joint1, joint2, joint3, joint4, joint5, joint6, joint7]
  initial_q: [0, 0, 0, -1.5, 0, 1.5, 0]
  T_flange_camera: [[1,0,0,0],[0,1,0,0],[0,0,1,0.1],[0,0,0,1]]
  gripper_links: [hand, left_finger, right_finger]
  fixed_joint_positions: {finger_joint: 0.04}
  mesh_packages: {robot_description: /path/to/robot_description}
  srdf_file: robot.srdf
  tool_components:
    - id: camera_body
      link: flange
      size_m: [0.05, 0.05, 0.035]
      T_link_component: [[1,0,0,0],[0,1,0,0],[0,0,1,0.1],[0,0,0,1]]
  assembly_clearances: []
  model_evidence:
    controller_fk_verified: false
    gripper_verified: false
    camera_mount_verified: false
```

以上只是格式示例，矩阵/开度/尺寸不代表实际设备。机器人URDF不一定包含相机支架或加长手指；缺失附件必须单独补齐、记录测量或近似。对比控制器O_T_EE/F_T_EE和模型FK，验证基座/单位/零位/符号，不凭Panda、FR3或Research名称互换模型。不要忽略整个相机/线缆网格。

控制并不是数值adapter的一部分。`provided_controller` worker复用指定控制机的现有会话；`managed_scripts` worker先响应configure_control任务，在服务器输出控制脚本、所需运行环境及哈希，不自行执行未授权动作。两种方式都响应同一agent事件协议，并实际验证0.7rad/s对应的加速度、jerk、实时通信和连续停稳窗口。

Real adapters also require `robot.controller_joint_limits` with ordered `lower_rad`, `upper_rad`, independently verified `source`, optional `margin_rad` (default 0.02), and `robot.model_evidence.controller_joint_limits_verified: true`. The adapters intersect these bounds with model bounds before IK and reject an invalid initial state. Check the actual controller/model revision separately: identical FK does not imply identical joint limits. Never relabel reference URDF bounds as controller evidence.
