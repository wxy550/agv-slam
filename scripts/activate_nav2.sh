#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source /home/ztl/agv_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
for node in /map_server /amcl /controller_server /planner_server /bt_navigator /behavior_server /smoother_server /waypoint_follower /velocity_smoother; do
  for i in 1 2 3; do
    timeout 8 ros2 lifecycle set $node configure >/dev/null 2>&1 && break
    sleep 1
  done
  sleep 0.5
  timeout 8 ros2 lifecycle set $node activate >/dev/null 2>&1
  echo "$node -> $(timeout 8 ros2 lifecycle get $node 2>/dev/null)"
done
