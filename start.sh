#!/bin/bash
# ==========================================================
# Agibot D1 Max / Orin NX Bag Recorder - Start Script
# ==========================================================

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$DIR"

PORT=${1:-8080}
PID_FILE="$DIR/server.pid"
LOG_FILE="$DIR/server.log"
CONTAINER_NAME="${BAG_DOCKER_CONTAINER:-ros2_humble_navigation_release_ws}"

if [ -f "$PID_FILE" ]; then
    PID=$(cat "$PID_FILE")
    if ps -p "$PID" > /dev/null 2>&1; then
        echo "⚠️  服务已在运行中 (PID: $PID)"
        echo "👉 浏览器访问: http://192.168.168.100:$PORT"
        exit 0
    else
        rm -f "$PID_FILE"
    fi
fi

# 检查 Docker 容器是否在运行
if ! docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
    echo "⚠️  警告: Docker 容器 '${CONTAINER_NAME}' 未在运行！"
    echo "   请确认导航系统是否已启动。"
fi

# 启动后台服务
nohup python3 -u server.py "$PORT" > "$LOG_FILE" 2>&1 &
SERVER_PID=$!
echo "$SERVER_PID" > "$PID_FILE"

sleep 1

if ps -p "$SERVER_PID" > /dev/null 2>&1; then
    HOST_IP=$(hostname -I 2>/dev/null | awk '{print $1}')
    [ -z "$HOST_IP" ] && HOST_IP="192.168.168.100"
    echo "=========================================================="
    echo "✅ Agibot D1 Max 录包控制台后台启动成功！(PID: $SERVER_PID)"
    echo "🌐 浏览器访问: http://192.168.168.100:$PORT (或 http://$HOST_IP:$PORT)"
    echo "📁 录包保存位置: ${BAG_RECORDINGS_DIR:-/root/WorkSpace/3D_Navigation/jezetek_navigation_release_ws/pcds/recordings}"
    echo "🔗 快捷软链接  : $DIR/recordings"
    echo "📄 查看实时日志: tail -f $LOG_FILE"
    echo "⏹️ 停止服务命令: $DIR/stop.sh"
    echo "=========================================================="
else
    echo "❌ 启动失败，请查看日志: cat $LOG_FILE"
    rm -f "$PID_FILE"
    exit 1
fi
