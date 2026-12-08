#!/bin/bash
# ==========================================================
# Unitree B2 / TeamHD ARM Bag Recorder - Start Script
# ==========================================================

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$DIR"

PORT=${1:-8080}
PID_FILE="$DIR/server.pid"
LOG_FILE="$DIR/server.log"

if [ -f "$PID_FILE" ]; then
    PID=$(cat "$PID_FILE")
    if ps -p "$PID" > /dev/null 2>&1; then
        echo "⚠️  服务已在运行中 (PID: $PID)"
        echo "👉 浏览器访问: http://10.2.5.154:$PORT 或 http://192.168.12.165:$PORT"
        exit 0
    else
        rm -f "$PID_FILE"
    fi
fi

# 检查 Docker 容器是否在运行
if ! docker ps --format '{{.Names}}' | grep -q "^ros2_humble_navigation_release_ws$"; then
    echo "⚠️  警告: Docker 容器 'ros2_humble_navigation_release_ws' 未在运行！"
    echo "   请确认导航系统是否已启动。"
fi

# 启动后台服务
nohup python3 -u server.py "$PORT" > "$LOG_FILE" 2>&1 &
SERVER_PID=$!
echo "$SERVER_PID" > "$PID_FILE"

sleep 1

if ps -p "$SERVER_PID" > /dev/null 2>&1; then
    echo "=========================================================="
    echo "✅ Unitree B2 录包控制台后台启动成功！(PID: $SERVER_PID)"
    echo "💻 有线访问 (Ethernet): http://10.2.5.154:$PORT"
    echo "📱 无线访问 (WiFi)    : http://192.168.12.165:$PORT"
    echo "💻 内部网口 (Eth0)    : http://192.168.123.100:$PORT"
    echo "📁 录包保存位置: ~/WorkSpace/3D_Navigation/jezetek_navigation_release_ws/pcds/recordings"
    echo "🔗 快捷软链接  : ~/rosbags"
    echo "📄 查看实时日志: tail -f $LOG_FILE"
    echo "⏹️ 停止服务命令: $DIR/stop.sh"
    echo "=========================================================="
else
    echo "❌ 启动失败，请查看日志: cat $LOG_FILE"
    rm -f "$PID_FILE"
    exit 1
fi
