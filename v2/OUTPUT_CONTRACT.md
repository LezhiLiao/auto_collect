# v2 输出约定

objects和background是两个独立静态布局，wrist/fixed是每个布局内的相机角色。本轮已实际生成：

```text
full_process_test/
  config.yaml
  calibration/registration_report.json
  objects/                       # background/结构相同
    config_snapshot.yaml
    scene_snapshot.json
    review_record.json
    planned_trajectory.json
    plan_check_report.json
    trajectory.json              # 实测状态计算的相机位姿
    scan/
      summary.json
      states.jsonl
      samples/000000.json ...
      wrist/{color/,depth/,meta.json,index.csv}
      fixed/{color/,depth/,meta.json,index.csv}
  background/
    clearance_record.json
    scene_model_update.json
    ...
  reports/
  collection_summary.json
  run_status.json
```

每个scan/对应参考数据10_29_object_scan_1000的一组扫描。编号、RGB PNG、uint16 optical-Z depth与深度米制系数保持兼容；保存独立color/depth内参、畸变、depth-to-color外参以及是否对齐。原始深度未对齐，不能直接用RGB内参投影。

index.csv保存帧号、设备/主机时间及可读曝光/增益；states.jsonl保存对应stop、前后实测关节/TCP/速度/时间。源帧号在相机重启后可重置，连续输出frame编号不应混为硬件计数。没有硬件同步，保留时钟域和实际时间；缺失值不伪造。

T_A_B将B变到A。光学相机+X右、+Y下、+Z前。T_base_camera由对应实际父刚体位姿和手眼计算，不是计划值，也不是独立视觉真值。controller TCP、法兰和wrist_3_link明确区分。

本轮腕部T_parent_camera来源于已有标定并通过局部验证；固定相机T_base_fixed_camera=null、extrinsics_status=not_calibrated。原始数据记录设备身份；发布摘要省略序列号。状态详见 [标定说明](../docs/CALIBRATION_AND_COLMAP.md)。

物体452、背景300个视点/相机，总计1504 RGB + 1504 depth PNG、752行状态。最终完成按文件/索引/大小/哈希及状态对应审计判定。写入时验证SHA256和PNG形状/类型，最终审计没有重复全量哈希。计划/实测偏差只衡量跟踪，不是绝对几何准确度。

每阶段保存config/场景快照、计划版本/哈希和对应确认；背景另保存清场及额外布局变化。本轮物体有金属半球、背景无半球。未执行专门的光照HDR包围曝光，不把普通RGB记录说成已完成光照重建；未来lighting/输出须明确曝光/所属布局并单独审计。

持久数据和大计划在服务器，设备端仅有界RAM，经服务器写入校验确认后释放。只复用当前SSH，断线停止且不自动重连。目录格式兼容不等于已验证所有下游导入器；本轮没有运行COLMAP/3DGS。
