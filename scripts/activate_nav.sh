#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
for i in 1 2 3 4 5 6 7 8; do
  if ros2 lifecycle set /map_server configure >/dev/null 2>&1; then break; fi
  sleep 1
done
sleep 1
ros2 lifecycle set /map_server activate >/dev/null 2>&1
echo "map_server -> $(ros2 lifecycle get /map_server 2>/dev/null)"
