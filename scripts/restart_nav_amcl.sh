#!/usr/bin/env bash
# 以 AMCL 导航模式重启
cd /home/ztl/agv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0

pkill -9 -f "agv_base/nav_node" 2>/dev/null
pkill -9 -f "nav2_amcl" 2>/dev/null
pkill -9 -f "nav2_map_server/map_server" 2>/dev/null
pkill -9 -f "agv_base/chassis_node" 2>/dev/null
pkill -9 -f "agv_base/n10_lidar" 2>/dev/null
pkill -9 -f "agv_base/web_control" 2>/dev/null
pkill -9 -f "foxglove_bridge" 2>/dev/null
pkill -9 -f "ros2 launch agv_base" 2>/dev/null
sleep 3

setsid nohup ros2 launch agv_base nav_amcl.launch.py > /tmp/navamcl.log 2>&1 &
sleep 12
bash /home/ztl/activate_nav.sh
sleep 8
echo "=== 生命周期:"; grep -aE "managed|active" /tmp/navamcl.log | tail -3
echo "=== 导航日志:"; grep -aE "地图已加载|导航节点启动|定位|AMCL|ERROR" /tmp/navamcl.log | tail -6
