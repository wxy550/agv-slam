# AGV 导航模式（Nav2）· 2026-12-17

## 模式切换

```bash
~/switch_mode.sh nav      # 停建图 → 起导航（当前开机默认）
~/switch_mode.sh map      # 停导航 → 起建图（SLAM）
~/switch_mode.sh status   # 看当前状态
```

导航模式 = `agv-nav.service` → `agv_base nav2_agv.launch.py`
建图模式 = `agv-base.service`（slam_toolbox）+ `agv-foxglove.service`

## 导航模式有哪些节点

- `chassis_node`、`web_control`（`drive_enabled=False`，不抢 /cmd_vel）、
  `n10_lidar`（`/scan_raw`）、`nav_goal`、`foxglove_bridge`（8765）
- `scan_align`（去畸变 + ICP 对齐静态地图；导航模式也保留 —— 建图时的“偏移优化”）
- Nav2：`map_server`（`~/maps/nav_map.yaml`）+ `amcl` + `planner_server`(NavFn)
  + `controller_server`(DWB) + `behavior_server`(spin/backup/wait)
  + `bt_navigator` + `smoother_server` + `waypoint_follower` + `velocity_smoother`
- **不启动** `slam_toolbox`（导航模式不建图）；`scan_align` 保留（ICP 对齐静态地图）

## 地图

- 导航地图：`~/maps/nav_map.yaml` / `nav_map.pgm`（沿红线 (0,-2)→(2.2,0) 切过，保留房间一侧）
- 原图：`~/maps/room_20261217.pgm/.yaml`
- 换地图：`NAV_MAP=~/maps/xxx.yaml ~/switch_mode.sh nav`

## 初始定位（很重要）

  - AMCL 初始位姿默认 `(0.67, -0.41, yaw 0.087 rad = 5°)`（2026-12-17 扫图匹配修正）
- **小车必须在导航地图的保留区内**；当前小车在被切掉的走廊里，要先挪进房间
- 把车放到默认点附近（或任意已知点），然后：
  - 网页 `http://<板子IP>:8080/` 导航面板：填 x / y / yaw(°) → **设为初始位姿**
  - 或直接发布 `/initialpose`（PoseWithCovarianceStamped, frame=map）

## 发送导航目标（网页地图）

网页 `http://<板子IP>:8080/` 上的导航面板已换成地图：

- 地图上**点一下** → 红圈 = 终点（朝向自动取"机器人→终点"方向，可改"朝向(°)"）
- **▶ 开始导航** → 发送目标；**■ 取消导航**
- 蓝箭头 = 机器人当前位姿；青色线 = Nav2 规划路径；红圈 = 终点
- 按钮 **点击设初始位姿**：点地图后立即发 `/initialpose`（用"朝向(°)"作为车头朝向）
- 导航模式下旧的手动驾驶按键会隐藏

Foxglove（`ws://<板子IP>:8765`）看：`/map` `/scan_raw` `/plan`
`/local_costmap/costmap` `/global_costmap/costmap` `/amcl_pose` `/tf` `/odom`
（Foxglove Publish 面板也可直接发 `/goal_pose`）

## 机器人参数（config/nav2_params.yaml）

- footprint 0.32 × 0.28 m，最大线速度 0.18 m/s，最大角速度 0.6 rad/s
- 局部代价地图 3×3 m（滚动），障碍层 `/scan_raw`，inflation 0.28 m
- 全局代价地图：静态地图 + 障碍层 + 膨胀层
- 恢复行为：spin / backup / wait

## 注意

- 导航模式下手动驾驶禁用（`/drive` 返回 0）；要手动开车请切回建图模式
- 导航模式下"重新建图"会被拒绝
- 看日志：`journalctl -u agv-nav -f`
