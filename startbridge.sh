#!/bin/bash

PORT=9090
BRIDGE_SCRIPT="./deploy/fs-bridge.bash"

echo "检查端口 $PORT 是否被占用..."

# 查找占用端口的进程PID（优先使用 lsof，其次 ss）
PID=$(sudo lsof -t -i :$PORT 2>/dev/null)
if [ -z "$PID" ]; then
    PID=$(ss -tlnp | grep ":$PORT " | grep -Po 'pid=\K\d+')
fi

if [ -n "$PID" ]; then
    echo "端口 $PORT 被进程 $PID 占用，正在终止..."
    sudo kill $PID 2>/dev/null
    sleep 1
    # 如果还在，强制终止
    if kill -0 $PID 2>/dev/null; then
        echo "进程未退出，强制终止..."
        sudo kill -9 $PID
    fi
    echo "已清理端口占用。"
else
    echo "端口 $PORT 未被占用。"
fi

# 启动 rosbridge
echo "启动 rosbridge..."
bash "$BRIDGE_SCRIPT"