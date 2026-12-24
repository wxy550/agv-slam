#!/usr/bin/env bash
# 一键保存 SLAM 地图到 ~/maps/
source /opt/ros/humble/setup.bash
source /home/ztl/agv_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
NAME="${1:-room_$(date +%Y%m%d_%H%M)}"
mkdir -p ~/maps
echo "正在保存地图 → ~/maps/${NAME}.pgm / .yaml"
ros2 run nav2_map_server map_saver_cli -f "$HOME/maps/${NAME}" \
  --ros-args -p map_subscribe_transient_local:=false -p save_map_timeout:=20.0
ls -lh ~/maps/${NAME}.* 2>/dev/null
