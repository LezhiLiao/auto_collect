# GUI / Agent 协议

规范与操作步骤保存在可独立安装的skill中：[agent协议](../skills/collect-real2sim/references/protocol.md)。

GUI和agent共享HTTP事件通道。HTTP服务不自动启动机器人/相机或SSH；worker在当前已经授权的设备会话中执行任务，并提交真实设备证据、相机读回值和服务器上的数据集。真实采集需要适配当前安装，不是运行演示按钮便能驱动任意机器人。
