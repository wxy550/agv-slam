# RK3566 四驱 AGV · ROS2 底盘控制 + 激光建图

> 在 RK3566（Ubuntu 22.04 + ROS2 Humble）上实现四驱滑移转向小车的
> 网页实时控制、里程计融合、激光雷达建图，全部跑到一个 systemd 服务里。

![status](https://img.shields.io/badge/ROS2-Humble-blue) ![status](https://img.shields.io/badge/platform-RK3566-green)

---

## 一、功能

| 功能 | 说明 |
|---|---|
| **网页实时控制** | 浏览器/手机打开即用，手柄式按键，可组合「前进+左/右」走弧线 |
| **差速里程计** | 4 路编码器 + MPU6050 陀螺仪融合，转弯时信陀螺仪 |
| **激光建图** | 镭神 N10 雷达 + slam_toolbox，带扫描去畸变与 ICP 配准 |
| **死区补偿 / 看门狗 / 欠压保护** | 低速不卡死、松手即停、低电压强制停车 |
| **开机自启** | systemd 服务，上电即工作 |

## 二、硬件

| 部件 | 型号 / 参数 |
|---|---|
| 主控 | 定昌 DC-A566B-V02（RK3566，4×A55，1.9 GB，12 V） |
| 驱动板 | 幻尔四路编码电机驱动模块，I2C 地址 `0x34` |
| 电机 | JGB37-520（12 V 110 RPM）× 4 |
| 编码器 | 11 线 × 4 倍频 × 48 减速比 = 2112 脉冲/转 |
| 轮径 / 轮距 | 68 mm / 130 mm |
| 雷达 | 镭神 N10（USB 串口 CH9102，230400 8N1） |
| 姿态 | MPU6050（I2C `0x68`，与驱动板共用总线） |

### 接线

```
I2C-1（6P 触摸口）         驱动板          MPU6050
  脚1 GND          ────►   GND      ────►  GND
  脚2 SCL          ────►   SCL      ────►  SCL
  脚3 SDA          ────►   SDA      ────►  SDA
  脚6 3.3V         ────►   （不接）  ────►  VCC
```

轮系映射：**M1/M2 = 左侧，M3/M4 = 右侧**，前进时 `M1 + M2 − M3 − M4 +`

## 三、软件架构

```
┌────────────┐
│ N10 雷达    │──USB──► n10_lidar ──/scan──┐
└────────────┘                             │
                                           ▼
┌────────────┐                      scan_align ──/scan_pre──► slam_toolbox ──► /map
│ 编码器      │──I2C──► chassis_node ──/odom──┘                      │
│ MPU6050    │         │                                            ▼
└────────────┘         └──TF odom→base_link                  TF map→odom
                              ▲
                       web_control ──/tmp/agv_cmd.json（DDS 后备通道）
                              ▲
                       浏览器 :8080
```

| 节点 | 频率 | 职责 |
|---|---|---|
| `n10_lidar` | 6.3 Hz | 串口协议解析 → `/scan`（720 点） |
| `chassis_node` | 25 Hz | 编码器+陀螺仪 → `/odom`、TF；`/cmd_vel` → I2C 电机 |
| `scan_align` | 每帧 | 去畸变 + ICP 对齐地图 → `/scan_pre` |
| `slam_toolbox` | 每帧 | 扫描匹配 + 位姿图 + 回环 → `/map` |
| `web_control` | 20 Hz | 网页手柄 → `/cmd_vel` + 命令文件 |

## 四、安装

```bash
# 1. 依赖
sudo apt install -y ros-humble-ros-base ros-humble-slam-toolbox \
                    ros-humble-foxglove-bridge ros-humble-nav2-map-server

# 2. 克隆
mkdir -p ~/agv_ws/src && cd ~/agv_ws/src
git clone https://github.com/<your-name>/rk3566-agv-ros2.git
# 或者直接把 src/agv_base 拷到 ~/agv_ws/src/

# 3. 编译
cd ~/agv_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 4. 串口权限（雷达）
sudo tee /etc/udev/rules.d/99-lidar.rules <<'EOF'
KERNEL=="ttyACM*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", MODE="0666"
EOF
sudo udevadm control --reload && sudo udevadm trigger

# 5. I2C 权限
sudo tee /etc/udev/rules.d/99-i2c.rules <<'EOF'
KERNEL=="i2c-[0-9]*", MODE="0666"
EOF
sudo udevadm control --reload && sudo udevadm trigger
```

## 五、运行

```bash
source /opt/ros/humble/setup.bash
source ~/agv_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1      # 单机跑，避免 WiFi 多播干扰

ros2 launch agv_base agv.launch.py
```

然后浏览器打开 `http://<板子IP>:8080/` 即可控制小车。

看地图用 Foxglove：连接 `ws://<板子IP>:8765`，固定参考系 `map`，显示 `/map` 和 `/scan_pre`。

## 六、话题与 TF

| 话题 | 类型 | 说明 |
|---|---|---|
| `/scan` | LaserScan | 雷达原始扫描（frame `base_link`） |
| `/scan_pre` | LaserScan | 去畸变 + ICP 校准后（frame `laser_aligned`） |
| `/odom` | Odometry | 编码器 + 陀螺仪融合 |
| `/cmd_vel` | Twist | 速度指令 |
| `/map` | OccupancyGrid | 建图结果（5 cm 栅格） |
| `/imu` | Imu | （可选，默认并入底盘不单独发布） |

TF 树：

```
map ──slam_toolbox──► odom ──chassis_node──► base_link
                                               │
                                  scan_align───┴──► laser_aligned
```

## 七、关键参数

### chassis_node

```yaml
wheel_radius: 0.034     # m
track_width: 0.130      # m
ticks_per_rev: 2112.0
speed_per_ms: 86.0      # 1 m/s ≈ 86 单位（实测标定）
min_unit: 4.0           # 四轮可靠转动下限
max_speed_units: 23.0   # 防过流锁死
publish_rate: 25.0      # Hz（驱动板要求 ≥20 Hz）
```

### slam_params.yaml

```yaml
resolution: 0.05
minimum_travel_distance: 0.05    # 车慢，阈值要小
minimum_travel_heading: 0.05
map_update_interval: 0.5
transform_publish_period: 0.02   # map→odom 50 Hz
do_loop_closing: true
```

## 八、踩过的坑（供参考）

| 问题 | 现象 | 解决 |
|---|---|---|
| **I2C 必须重复起始位** | 电压/编码器偶发读到 0 或错乱 | `i2c_rdwr(write, read)` 一次完成 |
| **驱动板指令超时** | 单次下发后电机 1 秒自动停 | ≥20 Hz 持续刷新 |
| **上电后 type/polarity 复位** | 电机不响应闭环指令 | 启动时写 `type=3, pol=1` |
| **雷达角度镜像** | 车一转地图撕裂成圆盘 | 镭神顺时针扫描，角度取反 |
| **时间戳滞后** | 旋转时扫描层偏移 | 时间戳取一圈中点 + 逐点去畸变 |
| **DDS 发现不稳** | 网页正常但底盘收不到指令 | 合并到同一 launch + `ROS_LOCALHOST_ONLY=1` + 命令文件后备通道 |
| **编译 PCL 卡死** | 1.9 GB 板子编译时 OOM | 加 2 GB swap + `-j1` |
| **建图不更新** | 车动但地图不动 | 车速只有期望 40%，`minimum_travel_distance` 调小 |

## 九、开发过程中用到的工具

```bash
# 驱动板自检（离地！）
ros2 run agv_base emm_check 1 --jog

# 手动发布速度
ros2 topic pub -r 20 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}}"

# 保存地图
ros2 run nav2_map_server map_saver_cli -f ~/maps/room1 \
  --ros-args -p map_subscribe_transient_local:=false
```

## 十、文件说明

| 文件 | 状态 |
|---|---|
| `agv_base/chassis_node.py` | ✅ 使用中：底盘主节点 |
| `agv_base/web_control.py` | ✅ 使用中：网页控制 |
| `agv_base/n10_lidar.py` | ✅ 使用中：雷达驱动 |
| `agv_base/scan_align.py` | ✅ 使用中：扫描配准 |
| `agv_base/hiwonder_emm.py` | ✅ 使用中：驱动板 I2C 协议 |
| `agv_base/mpu6050.py` | ✅ 使用中：MPU6050 裸驱动 |
| `agv_base/emm_check.py` | ✅ 工具：驱动板自检 |
| `agv_base/map_filter.py` | ⚠️ 实验：投票式建图（未启用） |
| `agv_base/scan_preprocess.py` | ⚠️ 已并入 scan_align |
| `agv_base/mpu6050_node.py` | ⚠️ 已并入 chassis_node |
| `launch/hector.launch.py` + `config/hector_params.yaml` | ⚠️ Hector 方案（已弃用，留作对照） |

## 十一、License

MIT
