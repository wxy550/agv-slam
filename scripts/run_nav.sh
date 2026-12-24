#!/usr/bin/env bash
# 导航模式前台运行脚本（供 agv-nav.service 使用）
cd /home/ztl/agv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0

ros2 launch agv_base nav_amcl.launch.py &
LAUNCH_PID=$!

sleep 12
bash /home/ztl/activate_nav.sh

wait $LAUNCH_PID
