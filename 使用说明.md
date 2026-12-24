# RK3588 AGV 命令清单（SSH → 建图 / 导航 使用与调试）

板子：RK3588，WiFi `CU_Qe7u`，静态 **192.168.1.200/24**；用户 `ztl`，密码 `123456`（sudo 同）
网页：`http://192.168.1.200:8080/`

## 0. SSH

```bash
ssh ztl@192.168.1.200
```
- 有线直连备用：eth0 `192.168.10.158`（PC 设 192.168.10.2），eth1 `192.168.10.159`
- 查 IP：`ip -br addr`

## 1. 每个新终端先加载 ROS 环境（必做）

```bash
export ROS_DOMAIN_ID=2
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash
source ~/agv_ws/install/setup.bash
```
一次搞定（以后 `source ~/.agv_env`）：
```bash
cat > ~/.agv_env <<'EOF'
export ROS_DOMAIN_ID=2
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash
source ~/agv_ws/install/setup.bash
EOF
```
> 注意：`~/.bashrc` 只设置了 `ROS_DOMAIN_ID=2`，没有 source ROS。

## 2. 服务与模式切换

```bash
~/switch_mode.sh status     # 看各服务状态
~/switch_mode.sh map        # 建图（3588 上若报“sudo: 需要密码”，用下面手动命令）
~/switch_mode.sh nav        # 导航（默认地图 ~/maps/nav_map.yaml）
```

**→ 建图（SLAM）**
```bash
echo 123456 | sudo -S systemctl stop agv-nav
echo 123456 | sudo -S systemctl disable agv-nav
echo 123456 | sudo -S systemctl enable agv-base agv-foxglove
echo 123456 | sudo -S systemctl restart agv-base agv-foxglove
```
**→ 导航**
```bash
echo 123456 | sudo -S systemctl stop agv-base agv-foxglove
echo 123456 | sudo -S systemctl disable agv-base agv-foxglove
echo 123456 | sudo -S systemctl enable agv-nav
echo 123456 | sudo -S systemctl restart agv-nav
```
**→ 导航但用指定地图**
```bash
echo 123456 | sudo -S sed -i "s|exec ros2 launch agv_base nav2_agv.launch.py'|exec ros2 launch agv_base nav2_agv.launch.py map:=/home/ztl/maps/xxx.yaml'|" /etc/systemd/system/agv-nav.service
echo 123456 | sudo -S systemctl daemon-reload
echo 123456 | sudo -S systemctl restart agv-nav
# 改回默认：把 map:=... 去掉再改一遍
```
```bash
systemctl is-active agv-base agv-nav agv-foxglove
systemctl is-enabled agv-base agv-nav
journalctl -u agv-base -f
journalctl -u agv-nav  -f
journalctl -u agv-base --since '5 min ago' --no-pager | grep -a slam_toolbox
```

## 3. 建图（SLAM）使用流程

1. 切到建图模式
2. 浏览器 `http://192.168.1.200:8080/`：右栏手动驾驶（前进/后退/左/右/原地转/停车/加/减速）
3. 开一圈，左栏地图实时长出（`/map`）
4. 保存地图（**建图模式下、退出前**）：
```bash
~/save_map.sh myroom      # → ~/maps/myroom.pgm + myroom.yaml
~/save_map.sh nav_map     # 覆盖导航默认地图
ls -lh ~/maps/ ; cat ~/maps/myroom.yaml
```
5. 切到导航模式

## 4. 建图调试/自检

```bash
ros2 node list                                  # 应有 /chassis_node /n10_lidar /scan_align /slam_toolbox /web_control
ros2 topic list | grep -E 'map|scan|odom|cmd_vel'
ros2 topic hz /scan_raw                         # 雷达
ros2 topic hz /scan                             # scan_align 输出（costmap 用）
ros2 topic echo --once /map_metadata            # 地图 width/height/resolution/origin
ros2 topic echo --once /odom
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo map laser_aligned
ros2 topic echo --once /guard_status            # 警戒区 {"r":0.3,"stop":0.15,"min":..,"warn":..}
curl -s http://127.0.0.1:8080/status | head -c 500
curl -s http://127.0.0.1:8080/pose
journalctl -u agv-base --since '2 min ago' --no-pager | grep -aE 'scan_align|slam_toolbox'
```
- “重新建图”按钮 = `/reset-slam`（清空 slam 当前地图，**建完别点**）
- 改建图参数：`~/agv_ws/src/agv_base/config/slam_params.yaml`（resolution、闭环、map_update_interval…）→ `colcon build` → 重启 agv-base

## 5. 导航使用流程

1. 切到导航模式（带地图）
2. 网页：**重新定位**（`/relocalize`）或等 5 s 自动重定位 → 蓝箭头位置对得上 → 点终点 → 填朝向 → **▶ 开始导航**
3. 运行中：**■ 取消导航 / ■ 停 车**
4. 到达位置后 `nav_goal` 用底盘 IMU 闭环精确对准目标朝向

```bash
curl -s 'http://127.0.0.1:8080/goal?x=0.5&y=-0.3&yaw=0'
curl -s 'http://127.0.0.1:8080/cancel_goal'
curl -s 'http://127.0.0.1:8080/relocalize'
curl -s 'http://127.0.0.1:8080/cmd?c=stop'
curl -s 'http://127.0.0.1:8080/rotate?deg=30'
curl -s 'http://127.0.0.1:8080/initialpose?x=0&y=0&yaw=0'
```

## 6. 导航调试/自检

```bash
ros2 node list | grep -E 'nav2|amcl|map_server|controller|planner|nav_goal|scan_align'
ros2 topic echo --once /nav_status
ros2 topic echo --once /rotate_status
ros2 topic echo --once /guard_status
ros2 topic echo --once /plan
ros2 topic echo --once /amcl_pose
ros2 param get /controller_server FollowPath.max_vel_theta
ros2 param get /velocity_smoother max_velocity
ros2 param get /chassis_node guard_radius
journalctl -u agv-nav --since '2 min ago' --no-pager | grep -aE 'Failed to make progress|backup|警戒区|重新定位结果|nav_goal'
```
- 卡住常见原因（已修）：警戒区全向缩放把 `wz` 压 0、backup 被挡
- 局部代价地图：`/local_costmap/costmap`（大，建议看截图/guard.min）

## 7. 参数在哪 & 改完生效

| 文件 | 关键参数 |
|---|---|
| `agv_base/chassis_node.py` 默认 | `guard_radius 0.3`、`guard_stop 0.15`、`gyro_scale 120`、`lidar_yaw -2.407`、`kick_*`、`straight_*` |
| `launch/nav2_agv.launch.py` | i2c_bus 5、scan_align 窗口/gain/auto_reloc、nav_goal align_retries |
| `config/nav2_params.yaml` | DWB max_vel_theta 1.4 / acc 2.5、controller_frequency 12、inflation_radius 0.5 |
| `config/slam_params.yaml` | resolution 0.05、loop closure、map_update_interval 0.5 |
| `launch/agv.launch.py` | 建图模式 scan_align 参数 |

```bash
cd ~/agv_ws && source /opt/ros/humble/setup.bash && colcon build --packages-select agv_base
echo 123456 | sudo -S systemctl restart agv-base    # 或 agv-nav
cd ~/agv_ws/src && git log --oneline -5 && git status
```

## 8. 安全停车（每次操控完必做）

```bash
curl -s 'http://127.0.0.1:8080/cancel_goal'
curl -s 'http://127.0.0.1:8080/cmd?c=stop'
ros2 topic pub --rate 10 -t 15 /cmd_vel geometry_msgs/msg/Twist '{}'
curl -s http://127.0.0.1:8080/status | head -c 400    # 确认 nav idle + spd 0
```
网页也有 “■ 停车” 按钮。

## 9. 备份/版本

- 板子：`~/agv_backups/2026-12-24_afe7313/`
- PC：桌面 `AGV_RK3588当前版本_20261224/`、`AGV备份归档_20261224/`
- git：`cd ~/agv_ws/src && git log --oneline`（最新 105e8aa）
