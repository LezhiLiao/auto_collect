# 真实采集合同

原 DATA_CONTRACT.md 描述早期仿真，不能原样当作真实相机的声明。

真实运行目录保存 `planned_trajectory.json`、`trajectory.json`、`progress.json`、`run_status.json` 和 `scan/{states.jsonl,summary.json,wrist/,fixed/}`。`fixed` 指 overview 相机，每路含 `color/*.png`、`depth/*.png`、`meta.json`、`index.csv`。

RGB 与深度并不默认对齐。读取内参、畸变模型、depth_to_color 变换和深度单位；D405 的 inverse Brown 与普通 Brown 不能随意互换。深度是光学 Z，原始 uint16 需乘 `units_m`。

`state_before/after` 为曝光前后的实测状态，`T_base_wrist_camera = T_base_tcp @ T_tcp_wrist_camera`。计划位姿不是重建真值。overview 外参未复核时必须标记缺失，不能伪造已标定值。

采集等待连续稳定窗口，再请求曝光落在该窗口内的新帧。运动异常帧不写入；有限重试不放宽速度/漂移/安全阈值。发生位姿漂移、安全模式异常、上传失败或持续无法稳定时停止并保存原因。相机自检的连续编码吞吐告警与停稳单帧采集能力分开报告。

上传时复用同一条 SSH transport，服务器 SHA256 确认后才能删除 RAM 中对应图像；失败保留未确认数据。不因重试或上传切换而建立新 SSH 连接。完成前校验计数、尺寸、可读性、实际位姿及时间对应。`progress.json` 的旧值不能证明任务仍运行，最终看 `run_status.json` 和完整审计。

## 当前v2双阶段流程

入口和用户确认见 [四步流程](../v2/WORKFLOW.md)。objects与background是两个独立静态场景，wrist/fixed是每组内部的相机角色。当前背景500张是计划预算，不是已拍数量。

手眼父刚体必须与实测状态一致：通式为 T_base_camera = T_base_parent @ T_parent_camera。当前离线实例的parent为wrist_3_link，不能直接把controller TCP状态代入；须核对TCP设置和到父刚体的变换。USD原生关节解不直接作为控制器命令。

完整布局见 [v2输出约定](../v2/OUTPUT_CONTRACT.md)。物体/背景轨迹批准分别绑定当前计划版本；用户清场后仍须审阅并确认背景计划。
