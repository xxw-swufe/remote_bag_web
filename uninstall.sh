#!/bin/bash
# ==========================================================
# Agibot D1 Max Bag Recorder - Clean Uninstall Script
# ==========================================================
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVICE_NAME="remote-bag-web.service"
SERVICE_FILE="/etc/systemd/system/${SERVICE_NAME}"

echo "正在停止并卸载 ${SERVICE_NAME}..."
if systemctl list-unit-files | grep -q "^${SERVICE_NAME}"; then
    systemctl stop "$SERVICE_NAME" 2>/dev/null || true
    systemctl disable "$SERVICE_NAME" 2>/dev/null || true
fi

if [ -f "$SERVICE_FILE" ]; then
    rm -f "$SERVICE_FILE"
    systemctl daemon-reload
    echo "✅ 已移除 systemd 服务文件: $SERVICE_FILE"
fi

"$DIR/stop.sh" 2>/dev/null || true

echo "正在删除安装目录: $DIR"
rm -rf "$DIR"

echo "✅ 录包控制台及自启服务已彻底清理。"
echo "ℹ️  如还需清理已录制的 bag 文件，请按需删除: /root/WorkSpace/3D_Navigation/jezetek_navigation_release_ws/pcds/recordings"
