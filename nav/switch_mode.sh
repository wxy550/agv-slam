#!/usr/bin/env bash
# 建图 / 导航 模式切换
#   用法: ~/switch_mode.sh nav   → 停建图，起导航（静态地图 + AMCL + Nav2）
#         ~/switch_mode.sh map   → 停导航，起建图（SLAM）
# 导航地图默认 ~/maps/nav_map.yaml，可用 NAV_MAP 环境变量覆盖：
#   NAV_MAP=/home/ztl/maps/room_20261217_nav.yaml ~/switch_mode.sh nav
set -u
MODE="${1:-}"
SVC=/usr/bin/systemctl
case "$MODE" in
  nav)
    sudo -n $SVC stop agv-base agv-foxglove agv-slam 2>/dev/null
    sudo -n $SVC disable agv-base agv-foxglove 2>/dev/null
    sudo -n $SVC enable agv-nav >/dev/null 2>&1
    if [ -n "${NAV_MAP:-}" ]; then
      sudo -n $SVC set-environment "NAV_MAP=$NAV_MAP" 2>/dev/null || true
      sudo -n sed -i "s|^ExecStart=.*|ExecStart=/bin/bash -c 'source /opt/ros/humble/setup.bash \&\& source /home/ztl/agv_ws/install/setup.bash \&\& exec ros2 launch agv_base nav2_agv.launch.py map:=${NAV_MAP}'|" /etc/systemd/system/agv-nav.service 2>/dev/null
      sudo -n $SVC daemon-reload
    fi
    sudo -n $SVC restart agv-nav
    echo "已切到导航模式。"
    echo "  网页: http://192.168.1.41:8080/     Foxglove: ws://192.168.1.41:8765"
    echo "  查看状态: ~/switch_mode.sh status"
    ;;
  map)
    sudo -n $SVC stop agv-nav 2>/dev/null
    sudo -n $SVC disable agv-nav 2>/dev/null
    sudo -n $SVC enable agv-base agv-foxglove >/dev/null 2>&1
    sudo -n $SVC restart agv-base agv-foxglove
    echo "已切到建图模式（SLAM）。"
    ;;
  status)
    echo "agv-base     : $(systemctl is-active agv-base 2>/dev/null) ($(systemctl is-enabled agv-base 2>/dev/null))"
    echo "agv-nav      : $(systemctl is-active agv-nav 2>/dev/null) ($(systemctl is-enabled agv-nav 2>/dev/null))"
    echo "agv-foxglove : $(systemctl is-active agv-foxglove 2>/dev/null) ($(systemctl is-enabled agv-foxglove 2>/dev/null))"
    ;;
  *)
    echo "用法: $0 nav|map|status"; exit 1;;
esac
