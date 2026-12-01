# v2：两张全局图 + config 的双阶段采集流程

当前入口：[WORKFLOW.md](WORKFLOW.md)、[config.example.yaml](config.example.yaml)。用户依次确认物体轨迹、清场后的背景轨迹，再自动采集各自的数据；当前背景预算500张。

## 已验证与尚待联调

已验证：test1双图粗几何；test2的490个物体视点；test3的500个背景视点；独立逆解和全路径采样检查。静态预览与摘要见 [验证实例](examples/verified_20261201/README.md)。

尚未把新配置与本轮实时设备完整连通。首次实机运行要核对设备/控制器映射，完成小范围手眼检查与场景注册，连接真实起点，接入限速、停稳、相机触发和实测数据审计。历史硬件代码在仓库 experiments/20261115，仍依赖原控制工作区；本文不把它包装成通用可执行器。

## 离线源码的使用

test1/test2/test3保持本次实验的目录关系。脚本写入各自的outputs，工作目录由脚本自身位置确定。测试源码不是一个对任意照片和机器人均适用的黑盒；特别是test1的语义/像素观测和test3的木桌面多边形是本场景证据，需要agent按新图重新判断。

安装基础 requirements.txt 后，再安装 requirements-planning.txt。CJK图片字体使用 WenQuanYi Zen Hei；源USD读取需要能导入pxr的Python/Isaac环境。提取器可以先查看帮助：

```bash
python v2/test2/scripts/extract_robot_usd.py --help
# 在具备pxr运行时的Python中，按实际源文件执行：
python v2/test2/scripts/extract_robot_usd.py --source /server/assets/robot.usda
```

下列输入不随Git分发，需由当前阶段或服务器已有产物恢复：

- test1/inputs：当前两张原图与方向/尺寸记录；test1/outputs：对应场景和相机估计。
- test2/inputs：handeye.json、robot_kinematics.json、robot_meshes.npz；模型XML由离线构建生成。
- test2/outputs：物体计划及检查产物，test3联合复核会读取它。
- test3/inputs：清场后的场景、表面采样、模型与指向当前标定的引用。

在相应输入准备好后：

```bash
python v2/test2/scripts/run_offline.py
python v2/test3/scripts/run_offline.py
```

这些入口只做离线工作，**不会控制机器人**。test3/scripts/prepare_background.py是本实例输入准备器，会重写本实验默认配置；已经调整配置时不要无意重跑。完整实机采集遵循WORKFLOW的四步与两个计划确认点。

## Skill 与数据约定

- [从全局图推断区域](skills/infer-scene-from-global-views/SKILL.md)
- [相机中心规划与独立IK复核](skills/plan-verified-reconstruction-scan/SKILL.md)
- [输入契约](INPUT_CONTRACT.md)、[输出契约](OUTPUT_CONTRACT.md)

原始照片、模型权重、机器人网格、稠密轨迹和自包含大型HTML留在服务器，不进入Git。source_manifest.json记录本轮导出的源码及必要的路径调整；examples中是明确标记的派生验证摘要，不是原始采集数据。
