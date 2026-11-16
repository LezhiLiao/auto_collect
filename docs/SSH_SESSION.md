# 只使用一条持续 SSH 连接

这是用户要求，违反可能触发内网封禁。AGENTS.md 对维护者和生成的执行脚本都生效。

首次连接仅在用户已授权且没有现存连接时进行一次。交互工具需开启本地 PTY（tty=true），保证 stdin 可持续输入。示例：

```bash
ssh -tt -o ConnectionAttempts=1 -o ConnectTimeout=10   -o ServerAliveInterval=30 -o ServerAliveCountMax=3   -o ControlMaster=yes -o ControlPath=/dev/shm/auto_collect_ssh   -p <port> <user>@<server> bash
```

此后保留并复用交互会话。允许在已有 ControlMaster 传输中增加文件/命令通道，但不得新建 TCP/认证连接。仅设置 ControlPath 不够：socket 失效时 OpenSSH 可能回退到新连接；**必须同时设置 `ControlMaster=no` 和 `ProxyCommand=false`**，并先检查现有 socket。

```bash
export AUTO_COLLECT_SSH_CONTROL_PATH=/dev/shm/auto_collect_ssh
export AUTO_COLLECT_SSH_HOST=<user>@<server>
export AUTO_COLLECT_SSH_PORT=<port>
python scripts/ssh_session.py --command 'pwd'
```

此 helper 不包含建立连接或重连功能。控制连接丢失、socket 不存在或命令失败时直接报错；不循环重试。向用户报告后等待是否允许恢复连接。

采集 uploader 也使用相同配置。服务器验证 Python 和已有 gello bundle 可用 `AUTO_COLLECT_REMOTE_PYTHON`、`AUTO_COLLECT_REMOTE_BUNDLE` 指定；保持为环境配置，不把密码、Token、私钥写到 Git 或聊天。GitHub 的认证连接与内网 SSH transport 是不同通道；不要混淆为多次内网登录。
