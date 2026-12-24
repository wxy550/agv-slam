#!/usr/bin/env bash
# Nav2 模式前台运行（供 systemd 使用）
cd /home/ztl/agv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
ros2 launch agv_base nav2.launch.py &
LP=$!
sleep 28
bash /home/ztl/activate_nav2.sh
wait $LP
