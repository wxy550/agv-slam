#!/usr/bin/env bash
# 清理所有 nav2 / 底盘 / 导航进程（脚本文件，避免命令行自匹配）
for pat in "nav2_amcl" "nav2_map_server" "nav2_controller" "nav2_planner" "nav2_bt_navigator" \
           "nav2_behaviors" "nav2_smoother" "nav2_waypoint_follower" "nav2_velocity_smoother" \
           "nav2_lifecycle_manager" "agv_base/chassis_node" "agv_base/n10_lidar" \
           "agv_base/web_control" "agv_base/nav_node" "foxglove_bridge" "ros2 launch agv_base"; do
  pkill -9 -f "$pat" 2>/dev/null
done
sleep 3
echo "清理完成"
