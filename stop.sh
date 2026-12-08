#!/bin/bash
# ==========================================================
# Agibot D1 Max / Orin NX Bag Recorder - Stop Script
# ==========================================================

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PID_FILE="$DIR/server.pid"
CONTAINER_NAME="${BAG_DOCKER_CONTAINER:-ros2_humble_navigation_release_ws}"

echo "正在停止录包服务..."

# 先通过容器停止正在进行的录包
docker exec "$CONTAINER_NAME" bash -c "pkill -2 -f 'ros2 bag record' || true" 2>/dev/null

if [ -f "$PID_FILE" ]; then
    PID=$(cat "$PID_FILE")
    if ps -p "$PID" > /dev/null 2>&1; then
        kill -15 "$PID" 2>/dev/null || true
        for i in {1..10}; do
            if ! ps -p "$PID" > /dev/null 2>&1; then
                break
            fi
            sleep 0.5
        done
        if ps -p "$PID" > /dev/null 2>&1; then
            kill -9 "$PID" 2>/dev/null || true
        fi
        echo "✅ 服务进程 (PID: $PID) 已终止。"
    fi
    rm -f "$PID_FILE"
else
    pkill -f "python3.*server.py" 2>/dev/null || true
fi

echo "✅ 录包服务已完全停止。"
