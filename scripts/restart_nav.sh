#!/usr/bin/env bash
# 以导航模式重启（安全杀进程，不会误杀自己）
cd /home/ztl/agv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0

pkill -9 -f "agv_base/nav_node" 2>/dev/null
pkill -9 -f "agv_base/chassis_node" 2>/dev/null
pkill -9 -f "agv_base/n10_lidar" 2>/dev/null
pkill -9 -f "agv_base/web_control" 2>/dev/null
pkill -9 -f "agv_base/scan_align" 2>/dev/null
pkill -9 -f "async_slam_toolbox_node" 2>/dev/null
pkill -9 -f "foxglove_bridge" 2>/dev/null
pkill -9 -f "ros2 launch agv_base" 2>/dev/null
sleep 3

setsid nohup ros2 launch agv_base agv.launch.py mode:=nav > /tmp/nav.log 2>&1 &
sleep 25
echo "=== 进程数: $(pgrep -fc 'agv_base/')"
grep -aE "地图已加载|导航节点启动|全局重定位|定位|ERROR" /tmp/nav.log | tail -6
