#!/usr/bin/env bash
# 杀掉所有重复的导航相关进程
for pat in "agv_base/nav_node" "nav2_amcl/amcl" "nav2_map_server/map_server" "agv_base/chassis_node" "agv_base/n10_lidar" "agv_base/web_control" "foxglove_bridge" "ros2 launch agv_base"; do
  pkill -9 -f "$pat" 2>/dev/null
done
sleep 3
echo "清理完成"
