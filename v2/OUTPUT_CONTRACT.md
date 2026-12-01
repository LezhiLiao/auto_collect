# v2 输出约定草案

本次核对的真实样例：
/data/user/TwinAligner/demo/auto_recons/collected_data/10_29_object_scan_1000

该目录是一组扫描数据，内部 wrist 与 fixed 是两路相机。两路各 1000 张 RGB 和 1000 张 depth。不能把两台相机误解为物体/背景两组。

计划目录如下（不是已经生成的采集结果）：

```text
runs/<run_id>/
  config.snapshot.yaml
  resolved_config.json
  calibration/
    registration_report.json
  objects/
    planned_trajectory.json
    plan_check_report.json
    review_record.json
    trajectory.json
    scene_snapshot.json
    scan/
      states.jsonl
      summary.json
      wrist/{color/,depth/,meta.json,index.csv}
      fixed/{color/,depth/,meta.json,index.csv}
  background/
    planned_trajectory.json
    plan_check_report.json
    review_record.json
    trajectory.json
    scene_snapshot.json
    scan/
      states.jsonl
      summary.json
      wrist/{color/,depth/,meta.json,index.csv}
      fixed/{color/,depth/,meta.json,index.csv}
  lighting/
  reports/
  run_status.json
```

review_record.json记录当前阶段确认及其对应计划、场景、标定、模型和实时起点检查版本。背景阶段另存清场证据；清场信号与轨迹确认分别记录。

每个阶段的 scan/ 对应用户指定样例的根目录；沿用已有工程 objects/background + scan 布局。两个阶段是不同静态场景，分别重建，保留共同 robot_base/scene 标定便于后续对齐。

与真实样例兼容时必须保留：
- PNG 编号、原始 RGB 与 uint16 optical-Z depth、深度米制系数。
- 每路 color/depth 的独立内参/畸变模型及 depth_to_color 外参、是否对齐。
- index.csv 的帧号、主机与设备时间、曝光/增益等实际可读值；缺失值保持缺失。
- states.jsonl 的 stop 与图像对应、实测 state_before/state_after、关节/TCP/速度及时间。
- summary.json 的完整性、数量和完成状态，并明确标定有效性。
- 实际相机位姿、坐标约定、设备身份、安装与标定来源，计划值和实测值分开。
- 曝光窗口若只能保守估计，明确标注估计方法、时钟域及不确定性；不得伪造硬件同步。

核对到的历史事实：
- wrist: RealSense D405；fixed: RealSense D435I。身份与分辨率只是样例事实，不是当前绑定。
- 两路 capture_params.align_depth_to_color 均为 false；fixed 的 RGB/depth 分辨率不同。
- 样例 summary 的 extrinsics_status 为 not_calibrated；T_tcp_wrist_camera 和 T_base_fixed_camera 为 null。
- 样例保留了实测关节/TCP及速度与曝光前后状态。这些不能在 v2 中为了“只输出图片”而丢弃。

照明包围曝光保存到 lighting/ 并通过 manifest 引用所属布局、视点、球/半球几何和曝光；不直接混入普通重建帧序列改变静态/曝光语义。

数量/时间预算与成功状态分开：
- 预算耗尽、不可达或图像质量不合格应返回部分完成及原因。
- 只有真实文件、元数据及对应检查通过后才标记采集完成。
- schema/目录兼容不等于已通过下游导入器；实现时仍需用真实小样本验证。

所有持久数据在服务器。若设备端存在，使用有界 RAM 缓冲，经服务器确认后释放；服务器断连时停止采集，禁止逐帧 SSH 或自动重连。配置与脚本放在服务器不代表服务器天然能访问另一台电脑的 USB，相机接入端点需另行建立或复用。
