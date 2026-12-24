#!/usr/bin/env bash
for p in $(pgrep -f "colcon build"); do kill -9 $p 2>/dev/null; done
for p in $(pgrep -f "cc1plus"); do kill -9 $p 2>/dev/null; done
sleep 3
cd /home/ztl/agv_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select chuyun_navigation2 \
  --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF \
  --cmake-target lite_navigation_node
