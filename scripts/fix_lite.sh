#!/usr/bin/env bash
# 清理旧进程 + 补齐 chuyun_navigation2 的 local_setup 文件
for pat in "ros2 launch agv_base" "agv_base/chassis_node" "agv_base/n10_lidar" "agv_base/web_control" \
           "agv_base/nav_node" "foxglove_bridge" "nav2_" "amcl" "lifecycle_manager" "lite_navigation_node"; do
  pkill -9 -f "$pat" 2>/dev/null
done
sleep 3
D=/home/ztl/agv_ws/install/chuyun_navigation2/share/chuyun_navigation2
for f in local_setup.bash local_setup.sh local_setup.zsh local_setup.ps1; do
  [ -f "$D/$f" ] || echo "# chuyun_navigation2" > "$D/$f"
done
echo "cleanup done"
