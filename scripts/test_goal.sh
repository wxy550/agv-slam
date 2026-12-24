#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source /home/ztl/agv_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0
timeout 10 ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: $1, y: $2}, orientation: {w: 1.0}}}" >/dev/null 2>&1
sleep 1
journalctl -u agv-nav --since "10 sec ago" --no-pager 2>/dev/null | grep -aE "收到目标|不可达" | tail -2
