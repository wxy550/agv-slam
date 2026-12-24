#!/usr/bin/env bash
# 还原到 v2026-12-11-final 备份版本
set -e
PW=123456
V=/home/ztl/restore_tmp/v2026-12-11-final

echo "[1] 停止服务、清理进程"
printf "%s\n" "$PW" | sudo -S systemctl stop agv-base agv-foxglove agv-nav 2>/dev/null || true
for pat in "agv_base/chassis_node" "agv_base/n10_lidar" "agv_base/web_control" "agv_base/scan_align" \
           "agv_base/nav_node" "lite_navigation_node" "foxglove_bridge" "async_slam_toolbox_node" \
           "ros2 launch agv_base" "nav2_" "amcl" "lifecycle_manager" "static_transform_publisher"; do
  pkill -9 -f "$pat" 2>/dev/null || true
done
sleep 3
rm -f /tmp/agv_estop

echo "[2] 恢复源码"
cd /home/ztl/agv_ws
rm -rf src.bak.old 2>/dev/null || true
[ -d src ] && mv src src.bak.$(date +%s)
tar xzf $V/src_agv_base.tar.gz
ls src

echo "[3] 恢复服务文件"
printf "%s\n" "$PW" | sudo -S cp $V/agv-base.service $V/agv-foxglove.service /etc/systemd/system/
printf "%s\n" "$PW" | sudo -S rm -f /etc/systemd/system/agv-nav.service
printf "%s\n" "$PW" | sudo -S systemctl daemon-reload
printf "%s\n" "$PW" | sudo -S systemctl disable agv-nav 2>/dev/null || true
printf "%s\n" "$PW" | sudo -S systemctl enable agv-base agv-foxglove

echo "[4] 清理旧构建并编译"
rm -rf build install log
source /opt/ros/humble/setup.bash
colcon build --symlink-install 2>&1 | tail -3

echo "[5] 启动服务"
printf "%s\n" "$PW" | sudo -S systemctl start agv-base agv-foxglove
sleep 25
echo "base=$(systemctl is-active agv-base) fox=$(systemctl is-active agv-foxglove)"
