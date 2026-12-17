#!/usr/bin/env bash
# 从本备份目录恢复 AGV 系统（版本 2026-12-15，建图模式）
# 用法：先在笔记本把本目录 scp 到板子，再在板子上执行 bash restore.sh
set -e
V="$(cd "$(dirname "$0")" && pwd)"
echo "== 从 $V 恢复 =="

echo "[1/5] 停止服务、清理进程"
sudo systemctl stop agv-nav agv-base agv-foxglove 2>/dev/null || true
for pat in "agv_base/chassis_node" "agv_base/n10_lidar" "agv_base/web_control" \
           "agv_base/scan_align" "agv_base/nav_node" "lite_navigation_node" \
           "foxglove_bridge" "async_slam_toolbox_node" "ros2 launch agv_base" "nav2_"; do
  pkill -9 -f "$pat" 2>/dev/null || true
done
sleep 2
rm -f /tmp/agv_estop

echo "[2/5] 恢复源码（旧源码移到 ~/agv_src_old/，不留在工作区里）"
cd ~/agv_ws
mkdir -p ~/agv_src_old
[ -d src ] && mv src ~/agv_src_old/src.bak.$(date +%s)
tar xzf "$V/src_agv_base.tar.gz"

echo "[3/5] 恢复服务文件（含 CycloneDDS 配置）"
sudo cp "$V/agv-base.service" "$V/agv-foxglove.service" /etc/systemd/system/
sudo rm -f /etc/systemd/system/agv-nav.service
sudo systemctl daemon-reload
sudo systemctl disable agv-nav 2>/dev/null || true

echo "[4/5] 重新编译"
rm -rf build install log
source /opt/ros/humble/setup.bash
colcon build --symlink-install

echo "[5/5] 启动服务"
sudo systemctl enable agv-base agv-foxglove
sudo systemctl restart agv-base agv-foxglove
sleep 12
systemctl is-active agv-base agv-foxglove
echo "✅ 恢复完成（建图模式；SLAM 地图已重置）"
