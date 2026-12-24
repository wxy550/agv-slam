# RK3588 四驱 AGV · ROS2 底盘控制 + SLAM 建图 + Nav2 导航

> 由 RK3566（DC-A566B）项目迁移到 **RK3588（DC-A588）** 的完整版本：
> 网页控制 / IMU 闭环精确原地转 / slam_toolbox 建图 / Nav2 定位、规划、避障与到点朝向对准。
> 当前版本：**git 806cd91（2026-12-24）**

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue) ![platform](https://img.shields.io/badge/platform-RK3588-green)

---

## 一、功能

| 功能 | 说明 |
|---|---|
| **网页实时控制** | 左图右按钮（支持手机）；导航/建图两种模式，含“■ 停车”总停按钮 |
| **精确原地转** | `chassis_node` 用陀螺仪闭环转指定角度（`/rotate?deg=`、命中 → 停止），带起步 boost、最小转速、电压去抖 |
| **SLAM 建图** | 镭神 N10 雷达 + slam_toolbox（Karto/Ceres），scan_align 去畸变 + 相关匹配修正 odom |
| **Nav2 导航** | Navfn 全局规划 + DWB 控制 + 恢复行为；map_server 静态地图 + AMCL |
| **到点朝向对准** | 到达后由 `nav_goal` 用 `/cmd_rotate_deg`（IMU 闭环）对准目标 yaw |
| **先规划再转向** | `nav_goal` 先 `ComputePathToPose` 规划，再按路线方向原地转（>90° 才转，预留 20° 边行进边修正） |
| **0.3 m 警戒区** | 障碍进入 0.3 m（前/后扇区）→ 按距离线性减速（0.15 m 停）；网页画虚线圈，入侵变红 |
| **安全保护** | 指令超时 0.5 s 停车、欠压（连续 2 次低才触发）、I2C 掉线保护、起步/反转 kick、直行航向保持 |
| **开机自启** | systemd 服务：agv-base（建图）、agv-nav（导航）、agv-foxglove |

## 二、硬件

| 部件 | 型号 / 参数 |
|---|---|
| 主控 | 定昌 DC-A588（RK3588，8 核，16 GB）|
| 驱动板 | 幻尔四路编码电机驱动模块，I2C `0x34`（本机在 **I2C bus 5**）|
| 姿态 | MPU6050，I2C `0x68`（与驱动板同总线）|
| 雷达 | 镭神 N10，USB 串口（udev → `/dev/wheeltec_lidar`），230400 8N1 |
| 轮系 | 四驱滑移转向；轮径 68 mm，轮距 130 mm；符号 `[1,-1,-1,1]` |
| 网络 | WiFi CU_Qe7u 静态 `192.168.1.200/24`；eth0 `192.168.10.158`，eth1 `192.168.10.159` |
| ROS | Humble，**ROS_DOMAIN_ID=2**（3566 是 0）|

## 三、仓库结构

```
src/agv_base/             ROS2 包：chassis_node / n10_lidar / scan_align / web_control / nav_goal
  launch/                 agv.launch.py(建图)  nav2_agv.launch.py(导航)  slam.launch.py  foxglove.launch.py
  config/                 nav2_params.yaml  slam_params.yaml
maps/                     已保存地图（nav_map.yaml 为导航默认）
scripts/                  switch_mode.sh  save_map.sh  AGV_COMMANDS.md 等板子脚本
agv-base.service         建图全栈（底盘+雷达+scan_align+SLAM+网页，drive_enabled=True）
agv-nav.service          导航（map_server+AMCL+Nav2+scan_align+网页+nav_goal，drive_enabled=False）
agv-slam.service         slam_toolbox 单独服务（备用）
agv-foxglove.service     foxglove_bridge
udev/                    99-lidar.rules  99-i2c.rules
sudoers.d/ztl-agv        让 ztl 免密执行 systemctl / sed（网页“重新建图”需要）
```

## 四、安装/恢复（在 RK3588 上）

```bash
mkdir -p ~/agv_ws/src && cd ~/agv_ws/src
git clone https://github.com/wxy550/agv-slam.git agv-slam     # 或拷贝本仓库
ln -s agv-slam/src/agv_base ~/agv_ws/src/agv_base
cd ~/agv_ws && source /opt/ros/humble/setup.bash && colcon build --packages-select agv_base

sudo cp agv-slam/*.service /etc/systemd/system/
sudo cp agv-slam/udev/*.rules /etc/udev/rules.d/
sudo cp agv-slam/sudoers.d/ztl-agv /etc/sudoers.d/ && sudo chmod 0440 /etc/sudoers.d/ztl-agv
sudo udevadm control --reload && sudo systemctl daemon-reload
cp agv-slam/scripts/switch_mode.sh agv-slam/scripts/save_map.sh ~/ && chmod +x ~/*.sh
mkdir -p ~/maps && cp agv-slam/maps/* ~/maps/
```

依赖：ROS2 Humble + nav2 + slam_toolbox + cyclonedds；离线 deb 见本机备份。

## 五、使用

```bash
~/switch_mode.sh map     # 建图模式（agv-base）
~/switch_mode.sh nav     # 导航模式（agv-nav，默认地图 ~/maps/nav_map.yaml）
~/switch_mode.sh status
```
网页：`http://192.168.1.200:8080/`

**建图**：切 map → 网页右栏手动开一圈 → 左栏地图实时长 → 保存：
```bash
~/save_map.sh myroom        # → ~/maps/myroom.pgm/.yaml
~/save_map.sh nav_map       # 覆盖导航默认地图
```
**导航**：切 nav（换图：`NAV_MAP=/home/ztl/maps/myroom.yaml ~/switch_mode.sh nav` 或改 ExecStart 的 `map:=`）→ 网页“重新定位”→ 点终点+朝向 → 开始导航。

## 六、关键参数

- `chassis_node.py`：`i2c_bus=5`、`gyro_scale=120`（标定）、`lidar_yaw=-2.407`（base→laser）、`guard_radius=0.3`、`guard_stop=0.15`、`volt_low_count=2`、`rotate_min_rate=1.0`、`kick_*`（起步/反转）
- `nav2_agv.launch.py`：`scan_align` 搜索 ±0.15m/±0.15rad、gain 0.55、150 点、`process_hz=0`、空闲自动重定位（导航/对准阶段禁用）；`nav_goal`：`align_retries=1`、`prealign_threshold_deg=90`、`prealign_margin_deg=20`
- `nav2_params.yaml`：DWB（`min_vel_x 0`、`max_vel_theta 1.2`、`acc 0.7/1.8`、`PathAlign/PathDist 40`、`GoalAlign/GoalDist 12`、采样 8/20）；costmap `inflation_radius 0.5`；`controller_frequency 12`；`velocity_smoother` 20 Hz
- `slam_params.yaml`：`resolution 0.05`、`scan_topic /scan_pre`、闭环参数
- 警戒区：障碍进入 0.3 m → 按 `(d-0.15)/(0.3-0.15)` 缩放线速度；原地转不受限

## 七、历史

- RK3566（DC-A566B）原始版：底盘 + 网页 + SLAM；`README` 旧版本见 git 历史（commit `49bdc6a` 及更早）
- RK3588 迁移与迭代：`de730c5`→…→`806cd91`（I2C 总线、gyro_scale 标定、lidar_yaw、方向性警戒区、低电压去抖、DWB 调优、先规划后对准、预留 20° 等）
