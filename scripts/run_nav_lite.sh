#!/usr/bin/env bash
cd /home/ztl/agv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
exec ros2 launch agv_base nav_lite.launch.py
