"""四驱差速底盘 ROS2 节点（幻尔 EMM 四路编码电机驱动板，I2C 0x34）。

轮系配置（按 WS63 四驱固件的约定）：
    M1 = 左前   M2 = 左后        ← 左侧
    M3 = 右前   M4 = 右后        ← 右侧
    左侧 = M1 + M2 并联，右侧 = M3 + M4 并联（实车确认）

前进：左轮给正、右轮给负（右侧电机镜像安装），由 wheel_signs 参数控制：
    wheel_signs = [1, -1, -1, 1]   # M1+, M2-, M3-, M4+（2026-12-04 实车确认）

订阅  /cmd_vel         geometry_msgs/Twist
      /cmd_rotate_deg  std_msgs/Float32  原地转指定角度（度，+左/-右，0=取消）
发布  /odom            nav_msgs/Odometry
      /rotate_status   std_msgs/String   JSON: active/target_deg/moved_deg/err_deg
      TF        odom -> base_link
      ~/stopped  std_msgs/Bool

安全：cmd_timeout 秒没收到 /cmd_vel 就停车；速度变化受 ramp 限制。
"""

import json
import math
import os
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, Int32, String
import tf2_ros

from agv_base.hiwonder_emm import HiwonderEMM
from agv_base.mpu6050 import MPU6050


class ChassisNode(Node):

    def __init__(self):
        super().__init__('chassis_node')

        d = self.declare_parameter
        # ---- 机械参数 ----
        d('wheel_radius', 0.034)      # 轮半径 m（直径 68mm）
        d('track_width', 0.130)       # 左右轮距 m
        d('ticks_per_rev', 2112.0)    # 每轮转脉冲数：11 线 × 4 倍频 × 48 减速比
        # ---- 驱动板 ----
        d('i2c_bus', 1)               # /dev/i2c-1，按实测改
        d('i2c_addr', 0x34)
        d('motor_type', 3)            # 3 = JGB37-520
        d('encoder_polarity', 1)
        # ---- 轮系映射 ----
        d('left_ch', [0, 1])          # M1、M2（左侧）
        d('right_ch', [2, 3])         # M3、M4（右侧）
        d('wheel_signs', [1, -1, -1, 1])  # 前进时各路的速度符号
        # ---- 速度换算 ----
        d('speed_per_ms', 86.0)       # 1 m/s ≈ 86 单位（2026-12-04 里程计实测）
        d('max_speed_units', 23.0)    # 单路速度上限，防过流锁死（speed 40 四路同时会触发保护）
        d('min_voltage_mv', 6800)     # 低于此电压立即停车（供电不足会触发驱动板欠压保护）
        d('min_unit', 4.0)            # 四轮同时驱动时 <4 不可靠（实测）
        d('max_linear', 0.25)         # m/s
        d('max_angular', 1.6)         # rad/s
        d('left_gain', 1.0)           # 左右增益校准（抵消两侧机械差异）
        d('right_gain', 0.97)         # 右侧比左侧快 3.3%，实测校准
        d('cmd_timeout', 0.5)         # s
        d('ramp_step', 6.0)           # 每周期 speed 最大变化量
        d('publish_rate', 20.0)       # Hz
        d('turn_boost', 0.0)         # 转弯差速补偿 m/s：外轮 +2*boost，内轮不变
        d('kick_scale', 2.5)         # 方向反转时的冲击倍数（帮助冲破静摩擦）
        d('kick_cycles', 6)          # 冲击持续周期数（30Hz 下 6 周期 = 0.2 s）
        d('kick_max', 8.0)           # 冲击时的最大轮速单位（防起步过冲）
        d('volt_low_count', 2)      # 连续几次采样低于阈值才算欠压（滤掉偶发误读）
        d('guard_radius', 0.3)       # 警戒区半径 m（0=关闭）：区内有障碍→立刻减速
        d('guard_stop', 0.15)        # 警戒区内停车距离 m
        d('lidar_yaw', -2.407)       # base→laser 偏角 rad（只用给警戒区方向判断）
        d('use_imu', True)           # 用陀螺仪融合航向
        d('imu_weight', 0.985)       # 互补滤波系数（越大越信陀螺仪）
        d('imu_timeout', 0.3)        # IMU 数据超过该时间判为失效（秒）
        d('straight_kp', 1.0)        # 直线航向保持：角速度增益（0=关闭）
        d('straight_kth', 6.0)       # 直线航向保持：角度误差增益（1/rad）
        # ---- 原地转角度（闭环）----
        d('rotate_kp', 8.0)           # 比例增益：rad/s per rad 误差
        d('rotate_max_rate', 1.6)     # rad/s（= max_angular 上限，实测 1.6 启动快）
        d('rotate_tol_deg', 1.0)      # 到角停机阈值（度）
        d('rotate_timeout', 15.0)     # 转超时保护（s）
        d('rotate_boost_rate', 2.4)   # 起步中速（rad/s，<250°/s 陀螺仪量程）
        d('rotate_boost_cycles', 60)  # 起步中速最多持续周期（25Hz 下 60=2.4s）
        d('rotate_min_rate', 1.0)    # rad/s：小角度也至少给这个转速，避免轮速太小卡住

        g = self.get_parameter
        self.r = float(g('wheel_radius').value)
        self.track = float(g('track_width').value)
        self.tpr = float(g('ticks_per_rev').value)
        self.bus_no = int(g('i2c_bus').value)
        self.addr = int(g('i2c_addr').value)
        self.mtype = int(g('motor_type').value)
        self.pol = int(g('encoder_polarity').value)
        self.lch = list(g('left_ch').value)
        self.rch = list(g('right_ch').value)
        self.signs = list(g('wheel_signs').value)
        self.spd_per_ms = float(g('speed_per_ms').value)
        self.max_units = float(g('max_speed_units').value)
        self.min_mv = int(g('min_voltage_mv').value)
        self.min_unit = float(g('min_unit').value)
        self.gain_l = float(g('left_gain').value)
        self.gain_r = float(g('right_gain').value)
        self.turn_boost = float(g('turn_boost').value)
        self.max_v = float(g('max_linear').value)
        self.max_w = float(g('max_angular').value)
        self.timeout = float(g('cmd_timeout').value)
        self.ramp = float(g('ramp_step').value)
        rate = float(g('publish_rate').value)
        self.rate_hz = max(1.0, rate)

        self.m_per_tick = 2.0 * math.pi * self.r / self.tpr

        # ---- 驱动板初始化（带重试）----
        self.emm = None
        self._init_emm()

        # ---- 状态 ----
        self.low_voltage = False
        self.volt_fail = 0
        self._last_emm_try = 0.0
        self.kick = [0, 0, 0, 0]
        self.last_mode = 'stop'
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.base_units = (0.0, 0.0)
        self.hold_active = False
        self.straight_th = 0.0
        self.trim_i = 0.0
        self.trim_acc = 0.0
        self.settle_until = 0.0
        self.i2c_err = 0
        self.kick_scale = float(g('kick_scale').value)
        self.kick_cycles = int(g('kick_cycles').value)
        self.kick_max = float(g('kick_max').value)
        self.guard_radius = float(g('guard_radius').value)
        self.guard_stop = float(g('guard_stop').value)
        self.guard_min = 1e9
        self.guard_fwd = 1e9
        self.guard_back = 1e9
        self.guard_t = 0.0
        self.lidar_yaw = float(g('lidar_yaw').value)
        self._guard_pub_t = 0.0
        self.use_imu = bool(g('use_imu').value)
        self.imu_w = float(g('imu_weight').value)
        self.imu_timeout = float(g('imu_timeout').value)
        self.straight_kp = float(g('straight_kp').value)
        self.straight_kth = float(g('straight_kth').value)
        self.rot_kp = float(g('rotate_kp').value)
        self.rot_min_rate = float(g('rotate_min_rate').value)
        self.rot_max_rate = float(g('rotate_max_rate').value)
        self.rot_tol = math.radians(float(g('rotate_tol_deg').value))
        self.rot_timeout = float(g('rotate_timeout').value)
        self.rot_active = False
        self.rot_target = 0.0
        self.rot_start_yaw = 0.0
        self.rot_moved = 0.0
        self.rot_t0 = 0.0
        self.rot_imu = False
        self.rot_boost_left = 0
        self.get_logger().info('直行保持参数: kp=%.2f kth=%.2f' % (self.straight_kp, self.straight_kth))
        self.imu_wz = 0.0
        self.imu_yaw = 0.0             # 陀螺仪积分航向（rad，不折返）
        self._imu_last_t = time.monotonic()
        self.imu = None
        self.gyro_bias = (0.0, 0.0, 0.0)
        self.imu_ok_t = 0.0
        self._imu_stop = threading.Event()
        self.gyro_scale = 120.0  # 标定: 3588 上 90°→89.55°、180°→172°（relocalize）; 131 会多转约 16%
        self._init_imu()
        self.tick = 0
        self.target = [0.0, 0.0, 0.0, 0.0]   # 目标 speed（M1~M4，含符号）
        self.current = [0.0, 0.0, 0.0, 0.0]  # 实际下发
        self.last_cmd_t = None
        self.x = self.y = self.th = 0.0
        self.last_enc = None

        # ---- ROS 接口 ----
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(Float32, 'cmd_rotate_deg', self.on_rotate_cmd, 5)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan_guard, 2)
        self.pub_guard = self.create_publisher(String, 'guard_status', 5)
        from sensor_msgs.msg import Imu
        self.create_subscription(Imu, 'imu', self.on_imu, 20)
        self.pub_odom = self.create_publisher(Odometry, 'odom', 20)
        self.pub_stop = self.create_publisher(Bool, '~/stopped', 5)
        self.pub_batt = self.create_publisher(Int32, 'battery_mv', 5)
        self.pub_rot = self.create_publisher(String, 'rotate_status', 10)
        self.tf_br = tf2_ros.TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / rate, self.on_timer)

        self.get_logger().info(
            'chassis_node 启动: r=%.3fm 轮距=%.3fm 每转%.0f脉冲 (%.4f mm/脉冲) '
            '左=%s 右=%s 符号=%s 1m/s=%.0f单位'
            % (self.r, self.track, self.tpr, self.m_per_tick * 1000,
               self.lch, self.rch, self.signs, self.spd_per_ms))

    # ---------------- 驱动板 ----------------
    def _init_imu(self):
        try:
            self.imu = MPU6050(self.bus_no, 0x68)
            bx, by, bz = self.imu.gyro_bias(100, 0.004)
            self.gyro_bias = (bx, by, bz)
            self.get_logger().info(
                'IMU 零偏: X=%+.2f Y=%+.2f Z=%+.2f °/s'
                % (bx / 131.0, by / 131.0, bz / 131.0))
        except Exception as e:
            self.imu = None
            self.get_logger().warn('IMU 初始化失败: %s' % e)
            return

        # 后台线程读 IMU：I2C 若卡住只影响这个线程，控制循环照常跑
        def _imu_loop():
            d2r = 0.0174533
            while not self._imu_stop.is_set():
                try:
                    _, _, _, _, _, gz = self.imu.read_all()
                    self.imu_wz = (gz - self.gyro_bias[2]) / self.gyro_scale * d2r
                    t_i = time.monotonic()
                    dt_i = t_i - self._imu_last_t
                    if 0.0 < dt_i < 0.5:
                        self.imu_yaw += self.imu_wz * dt_i
                    self._imu_last_t = t_i
                    self.imu_ok_t = time.time()
                except Exception as e:
                    if not getattr(self, '_imu_err_logged', False):
                        self._imu_err_logged = True
                        try:
                            self.get_logger().warn('IMU 读取异常: %s' % e)
                        except Exception:
                            pass
                time.sleep(0.03)

        self.get_logger().info('IMU对象: %s' % (self.imu is not None))
        self._imu_stop = threading.Event()
        threading.Thread(target=_imu_loop, daemon=True).start()

    def _init_emm(self):
        self._last_emm_try = time.time()
        for attempt in range(2):
            emm = None
            try:
                emm = HiwonderEMM(self.bus_no, self.addr)
                mv = emm.voltage_mv()
                emm.init_closed_loop(self.mtype, self.pol)
                if self.emm is not None and self.emm is not emm:
                    try:
                        self.emm.close()
                    except Exception:
                        pass
                self.emm = emm
                self.get_logger().info(
                    'EMM 已连接: 电池 %d mV, type=%d pol=%d'
                    % (mv, emm.motor_type(), emm.encoder_polarity()))
                return True
            except Exception as e:
                if emm is not None:
                    try:
                        emm.close()
                    except Exception:
                        pass
                self.get_logger().warn(
                    'EMM 初始化第 %d 次失败 (bus=%d): %s'
                    % (attempt + 1, self.bus_no, e))
                time.sleep(0.05)
        self.emm = None
        self.get_logger().error(
            'EMM 初始化失败 —— 检查 I2C 接线/供电，或换 i2c_bus 参数')
        return False

    # ---------------- 控制 ----------------
    def on_scan_guard(self, msg: LaserScan):
        best = 1e9
        fwd = 1e9
        back = 1e9
        inc = msg.angle_increment
        a0 = msg.angle_min
        beta = self.lidar_yaw
        for i, v in enumerate(msg.ranges):
            if not (v > 0.02) or not math.isfinite(v):
                continue
            if v < best:
                best = v
            a = a0 + i * inc - beta          # 转成 base 坐标系角度
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) <= 1.396:              # ±80° 前扇区
                if v < fwd:
                    fwd = v
            elif abs(a) >= (math.pi - 1.396):  # ±80° 后扇区
                if v < back:
                    back = v
        self.guard_min = best
        self.guard_fwd = fwd
        self.guard_back = back
        self.guard_t = time.time()

    def _guard_scale(self, d):
        if self.guard_radius <= 0.0 or (time.time() - self.guard_t) > 0.6:
            return 1.0
        if d >= self.guard_radius:
            return 1.0
        if d <= self.guard_stop:
            return 0.0
        return (d - self.guard_stop) / (self.guard_radius - self.guard_stop)

    def on_cmd(self, msg: Twist):
        # 原地转角度进行中：忽略 0 速保活（web 20Hz 发的 0）；收到非零 cmd_vel 就中止转动
        if self.rot_active:
            if abs(msg.linear.x) > 0.01 or abs(msg.angular.z) > 0.01:
                self._finish_rot('cmd_vel')
            else:
                return
        self._apply_cmd(msg.linear.x, msg.angular.z)

    def _apply_cmd(self, vx_raw, wz_raw, max_w=None):
        vx = max(-self.max_v, min(self.max_v, vx_raw))
        mw = self.max_w if max_w is None else float(max_w)
        wz = max(-mw, min(mw, wz_raw))
        self.last_cmd_t = time.time()

        # 转弯差速补偿：内轮速度不变，外轮加快 2*boost
        #   vx' = vx + sign(vx)*boost
        #   wz' = wz + sign(wz)*2*boost/L
        if self.turn_boost > 0 and abs(vx) > 0.02 and abs(wz) > 0.02:
            sx = 1.0 if vx > 0 else -1.0
            vx = vx + sx * self.turn_boost
            wz = wz + math.copysign(2.0 * self.turn_boost / self.track, wz)

        # 警戒区：只在“朝障碍物方向移动”时减速；原地转向 wz 不受限（否则会卡死）
        if vx > 0.02:
            vx *= self._guard_scale(self.guard_fwd)
        elif vx < -0.02:
            vx *= self._guard_scale(self.guard_back)

        # 差速逆解
        v_l = vx - wz * self.track / 2.0
        v_r = vx + wz * self.track / 2.0

        # 转成驱动板的 speed 单位，再叠加各自符号
        unit_l = max(-self.max_units, min(self.max_units, v_l * self.spd_per_ms))
        unit_r = max(-self.max_units, min(self.max_units, v_r * self.spd_per_ms))

        unit_l *= self.gain_l
        unit_r *= self.gain_r

        # 死区补偿：小速度直接抬到最小可动值，否则轮子不转会导致转向失真
        if 0 < abs(unit_l) < self.min_unit:
            unit_l = math.copysign(self.min_unit, unit_l)
        if 0 < abs(unit_r) < self.min_unit:
            unit_r = math.copysign(self.min_unit, unit_r)

        self.target[0] = self.signs[0] * unit_l   # M1 左前
        self.target[1] = self.signs[1] * unit_l   # M2 左后（同左侧）
        self.target[2] = self.signs[2] * unit_r   # M3 右前（右侧）
        self.target[3] = self.signs[3] * unit_r   # M4 右后（同右侧）

        # ---- 模式切换保护 ----
        # 原地转 ↔ 直线/后退 切换时两侧同时从 0 加速，否则一侧先到目标会跑出弧线
        if abs(wz) > 0.15 and abs(vx) < 0.02:
            mode = 'spin'
        elif abs(vx) >= 0.02:
            mode = 'linear'
        else:
            mode = 'stop'
        if mode != self.last_mode and (mode == 'linear' or self.last_mode == 'linear'):
            self.current = [0.0, 0.0, 0.0, 0.0]
            self.kick = [0, 0, 0, 0]
            self.trim_i = 0.0
            self.trim_acc = 0.0
            if mode == 'linear':
                # 切到直线后先稳 0.5 秒再做航向保持（转向残留的旋转还没停）
                self.settle_until = time.time() + 0.5
        self.last_mode = mode
        self.cmd_vx = vx
        self.cmd_wz = wz
        self.base_units = (unit_l, unit_r)

        self.get_logger().info(
            'RX cmd_vel vx=%.2f wz=%.2f → 目标 M1=%.1f M2=%.1f M3=%.1f M4=%.1f'
            % (vx, wz, self.target[0], self.target[1], self.target[2], self.target[3]),
            throttle_duration_sec=1.0)

    # ---------------- 原地转指定角度（IMU 闭环） ----------------
    def _publish_rot(self, active, reason=''):
        try:
            self.pub_rot.publish(String(data=json.dumps({
                'active': bool(active),
                'reason': reason,
                'target_deg': round(math.degrees(self.rot_target), 2),
                'moved_deg': round(math.degrees(self.rot_moved), 2),
                'err_deg': round(math.degrees(self.rot_target - self.rot_moved), 2),
                'src': 'imu' if self.rot_imu else 'odom',
            })))
        except Exception:
            pass

    def _finish_rot(self, reason):
        if not self.rot_active:
            return
        yaw = self.imu_yaw if self.rot_imu else self.th
        self.rot_moved = yaw - self.rot_start_yaw
        self.rot_active = False
        self.rot_boost_left = 0
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.target = [0.0, 0.0, 0.0, 0.0]
        self.current = [0.0, 0.0, 0.0, 0.0]
        self.last_cmd_t = time.time()
        self.get_logger().info(
            '原地转结束(%s): 目标 %+.1f° 实际 %+.1f° 误差 %+.2f° (%s)'
            % (reason, math.degrees(self.rot_target), math.degrees(self.rot_moved),
               math.degrees(self.rot_target - self.rot_moved),
               'imu' if self.rot_imu else 'odom'))
        self._publish_rot(False, reason)

    def on_rotate_cmd(self, msg: Float32):
        deg = float(msg.data)
        if abs(deg) < 0.01:
            if self.rot_active:
                self._finish_rot('cancel')
            return
        deg = max(-720.0, min(720.0, deg))
        self.rot_imu = (self.use_imu and self.imu is not None
                        and (time.time() - self.imu_ok_t) < self.imu_timeout)
        self.rot_start_yaw = self.imu_yaw if self.rot_imu else self.th
        self.rot_target = math.radians(deg)
        self.rot_moved = 0.0
        self.rot_active = True
        self.rot_boost_left = int(self.get_parameter('rotate_boost_cycles').value)
        self.rot_t0 = time.time()
        self.last_cmd_t = time.time()
        self.get_logger().info('原地转开始: 目标 %+.1f° 源=%s'
                               % (deg, 'imu' if self.rot_imu else 'odom'))
        self._publish_rot(True)

    def _rot_step(self):
        if not self.rot_active:
            return
        if self.rot_imu and (time.time() - self.imu_ok_t) > 1.0:
            self._finish_rot('imu lost')
            return
        yaw = self.imu_yaw if self.rot_imu else self.th
        self.rot_moved = yaw - self.rot_start_yaw
        err = self.rot_target - self.rot_moved
        if (time.time() - self.rot_t0) > self.rot_timeout:
            self._finish_rot('timeout')
            return
        tol = math.radians(float(self.get_parameter('rotate_tol_deg').value))
        if abs(err) <= tol:
            self._finish_rot('done')
            return
        kp = float(self.get_parameter('rotate_kp').value)
        wmax = float(self.get_parameter('rotate_max_rate').value)
        w = max(-wmax, min(wmax, kp * err))
        if abs(w) < self.rot_min_rate and abs(err) > tol:
            w = math.copysign(self.rot_min_rate, err)
        self.last_cmd_t = time.time()
        # 起步中速：还没动起来时用 rotate_boost_rate（2.4rad/s，避开陀螺仪 250°/s 饱和），
        # 一动就停（|imu_wz|>0.25），之后回到 A 控制的 w。
        if (self.rot_boost_left > 0 and abs(self.imu_wz) < 0.25
                and abs(err) > math.radians(10.0)):
            br = float(self.get_parameter('rotate_boost_rate').value)
            self._apply_cmd(0.0, math.copysign(br, err), max_w=br)
            self.rot_boost_left -= 1
        else:
            if abs(self.imu_wz) > 0.25:
                self.rot_boost_left = 0
            self._apply_cmd(0.0, w)
        self._publish_rot(True)

    def _ramp(self):
        for i in range(4):
            tgt, cur = self.target[i], self.current[i]
            # 方向反转：直接跳到目标，并在接下来 3 个周期给 1.5x 冲击，
            # 帮助轮子冲破静摩擦（否则会卡 1~2 秒）
            if tgt * cur < 0 and abs(tgt) > 0.5:
                if abs(cur) < 3.0:
                    # 真正从静止起步：给冲击帮助冲破静摩擦
                    self.current[i] = tgt
                    self.kick[i] = self.kick_cycles
                else:
                    # 运行中反向（原地转→后退）：只走正常斜坡，避免单侧 2.5 倍导致跑偏
                    self.current[i] = cur + math.copysign(self.ramp, tgt - cur)
                continue
            # 从静止起步（直线）：也给一小段冲击帮助冲破静摩擦；转向有自己的 boost
            if (abs(cur) < 0.5 and abs(tgt) > 0.5 and self.kick[i] <= 0
                    and self.last_mode in ('linear', 'spin') and not self.rot_active):
                self.current[i] = tgt
                self.kick[i] = self.kick_cycles
                continue
            if self.kick[i] > 0:
                v = max(-self.kick_max, min(self.kick_max, tgt * self.kick_scale))
                self.current[i] = max(-self.max_units, min(self.max_units, v))
                self.kick[i] -= 1
                continue
            diff = tgt - cur
            if abs(diff) > self.ramp:
                self.current[i] = cur + math.copysign(self.ramp, diff)
            else:
                self.current[i] = tgt

    # ---------------- 周期任务 ----------------
    def _poll_cmd_file(self):
        """DDS 不可靠时的后备通道：直接读 web_control 写的文件。

        只在 /cmd_vel 静默 >200ms 时才读，避免和 DDS 双路重复触发；
        先看 mtime，避免每 40ms 解析 JSON。
        """
        now = time.time()
        if self.last_cmd_t is not None and (now - self.last_cmd_t) < 0.2:
            return
        try:
            st = os.stat('/tmp/agv_cmd.json')
        except OSError:
            return
        if (now - st.st_mtime) > 0.5:
            return
        try:
            with open('/tmp/agv_cmd.json') as f:
                d = json.load(f)
            msg = Twist()
            msg.linear.x = float(d.get('x', 0.0))
            msg.angular.z = float(d.get('z', 0.0))
            self.on_cmd(msg)
        except Exception:
            pass

    def on_timer(self):
        if self.emm is None:
            # 驱动板没就绪（开机没上电 / I2C 掉线）：每 2s 重试，避免永久失能
            if (time.time() - self._last_emm_try) >= 2.0:
                self._init_emm()
            return

        self._poll_cmd_file()

        # 原地转角度闭环（它会每周期刷新 last_cmd_t，不受看门狗影响）
        if self.rot_active:
            self._rot_step()

        # 看门狗：超时没指令就刹停
        if self.last_cmd_t is None or (time.time() - self.last_cmd_t) > self.timeout:
            if any(abs(c) > 1e-6 for c in self.current):
                self.get_logger().info('超时无指令 → 停车', throttle_duration_sec=2.0)
            self.target = [0.0, 0.0, 0.0, 0.0]

        # 警戒区状态发布（web 用）+ 日志
        now_t = time.time()
        if now_t - self._guard_pub_t > 0.2:
            self._guard_pub_t = now_t
            fresh = (now_t - self.guard_t) < 0.6
            self.pub_guard.publish(String(data=json.dumps({
                'r': self.guard_radius, 'stop': self.guard_stop,
                'min': (round(self.guard_min, 2) if fresh else None),
                'warn': bool(fresh and self.guard_min < self.guard_radius)})))
            if fresh and self.guard_min < self.guard_radius:
                self.get_logger().warn('⚠ 警戒区入侵: 最近 %.2f m → 减速' % self.guard_min,
                                       throttle_duration_sec=2.0)

        # 每 5 个周期测一次电压；欠压立即停车并锁存，恢复后才允许再动
        self.tick += 1
        if self.tick % 5 == 1:
            try:
                mv = self.emm.voltage_mv()
            except Exception:
                mv = 0
            if mv <= 0:
                self.volt_fail += 1
            else:
                self.volt_fail = 0
            # 读到 0（掉线/读失败）连续 3 次也算故障，不能当作"电压正常"
            cond_low = (0 < mv < self.min_mv) or (mv <= 0 and self.volt_fail >= 3)
            if cond_low:
                self.volt_low_cnt = getattr(self, 'volt_low_cnt', 0) + 1
            else:
                self.volt_low_cnt = 0
            if cond_low and self.volt_low_cnt >= int(self.get_parameter('volt_low_count').value):
                if not self.low_voltage:
                    self.get_logger().error(
                        '欠压/读数异常 %d mV（阈值 %d mV）→ 停车'
                        '（检查驱动板供电，别走升压模块）' % (mv, self.min_mv))
                self.low_voltage = True
                if self.rot_active:
                    self._finish_rot('low_voltage')
                self.target = [0.0, 0.0, 0.0, 0.0]
                self.current = [0.0, 0.0, 0.0, 0.0]
            elif self.low_voltage and mv >= self.min_mv:
                self.low_voltage = False
                self.get_logger().info('电压恢复 %d mV，可继续驱动' % mv)
            if mv > 0:
                self.pub_batt.publish(Int32(data=int(mv)))

        # ---- 直线航向保持：有前进/后退、没有转向指令时，用姿态传感器(陀螺仪)稳住直线 ----
        straight_ok = (self.straight_kp > 0 and abs(self.cmd_wz) < 0.05
                       and abs(self.cmd_vx) > 0.02
                       and self.use_imu and self.imu is not None
                       and (time.time() - self.imu_ok_t) < self.imu_timeout
                       and self.last_mode == 'linear'
                       and time.time() > self.settle_until)
        if straight_ok:
            if not self.hold_active:
                # 进入直行：锁住当前航向作为目标，之后偏了就拉回来
                self.hold_active = True
                self.straight_th = self.th
                self.trim_i = 0.0
                self.trim_acc = 0.0
            ul, ur = self.base_units
            scale = (self.track / 2.0) * self.spd_per_ms
            # 角度误差 + 角速度 双环：偏航角越大、转得越快，修正量越大
            e = math.atan2(math.sin(self.th - self.straight_th),
                           math.cos(self.th - self.straight_th))
            k_rate = self.straight_kp * self.imu_wz * scale
            k_ang = self.straight_kth * e * scale
            # 积分只由角速度驱动（消除左右轮机械不对称），限幅、慢积分
            if abs(self.imu_wz) < 0.12:
                self.trim_i = max(-3.0, min(3.0,
                    self.trim_i + k_rate * (1.0 / self.rate_hz) * 0.4))
            k_total = max(-6.0, min(6.0, k_rate + k_ang + self.trim_i))
            self.trim_acc += k_total
            c_int = int(round(self.trim_acc))
            self.trim_acc -= c_int
            # 正修：左轮加速、右轮减速 → 车头向右拉回
            ul = max(-self.max_units, min(self.max_units, ul + c_int))
            ur = max(-self.max_units, min(self.max_units, ur - c_int))
            self.target[0] = self.signs[0] * ul
            self.target[1] = self.signs[1] * ul
            self.target[2] = self.signs[2] * ur
            self.target[3] = self.signs[3] * ur
            self.get_logger().info(
                '直行修正: 偏差=%+.1f° 角速度=%+.3f 轮速修正=%+d (%.1f/%.1f)'
                % (math.degrees(e), self.imu_wz, c_int, ul, ur),
                throttle_duration_sec=1.0)
        else:
            self.hold_active = False
            self.trim_i = 0.0
            self.trim_acc = 0.0

        self._ramp()
        try:
            self.emm.set_speeds(*self.current)
            enc = self.emm.encoder_counts()
        except Exception as e:
            self.i2c_err += 1
            if self.i2c_err < 3:
                # 偶发冲突（IMU 抢总线）→ 只丢这一拍，不阻塞
                self.get_logger().warn('I2C 读失败(%d/3): %s' % (self.i2c_err, e),
                                       throttle_duration_sec=2.0)
                return
            self.get_logger().error('I2C 连续失败，重新初始化驱动板')
            self.i2c_err = 0
            self._init_emm()
            return
        self.i2c_err = 0

        self._publish_odom(enc)

    def on_imu(self, msg):
        self.imu_wz = msg.angular_velocity.z
        self.imu_stamp = self.get_clock().now()

    def _publish_odom(self, enc):
        now = self.get_clock().now()
        if self.last_enc is None:
            self.last_enc = enc
            self.last_t = now
            return

        dt = (now - self.last_t).nanoseconds * 1e-9
        if not (0.0 < dt < 0.5):
            dt = 1.0 / self.rate_hz

        d = [(enc[i] - self.last_enc[i]) for i in range(4)]
        self.last_enc = enc

        # 左/右两侧各取平均；乘符号把“前进”统一成正
        d_left = sum(d[i] * self.signs[i] for i in self.lch) / max(len(self.lch), 1)
        d_right = sum(d[i] * self.signs[i] for i in self.rch) / max(len(self.rch), 1)

        dl = d_left * self.m_per_tick
        dr = d_right * self.m_per_tick

        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.track

        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)

        # ---- 航向融合 ----
        enc_th = self.th + dth
        imu_fresh = (self.use_imu and self.imu is not None
                     and (time.time() - self.imu_ok_t) < 0.3)
        if imu_fresh:
            gyro_th = self.th + self.imu_wz * dt
            err = math.atan2(math.sin(enc_th - gyro_th), math.cos(enc_th - gyro_th))
            if abs(self.imu_wz) > 0.15 or self.rot_active:
                # 正在转弯/原地转角度：编码器打滑严重，完全信任陀螺仪
                self.th = gyro_th
            else:
                # 静止/直行：缓慢向编码器修正，抑制陀螺仪零偏漂移
                self.th = gyro_th + (1.0 - self.imu_w) * err
        else:
            self.th = enc_th
        self.last_t = now

        # 四元数
        qz = math.sin(self.th / 2.0)
        qw = math.cos(self.th / 2.0)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = ds / dt
        odom.twist.twist.angular.z = dth / dt
        for cov in (odom.pose.covariance, odom.twist.covariance):
            cov[0] = 0.02        # x
            cov[7] = 0.02        # y
            cov[14] = 1e3        # z 未观测
            cov[21] = 1e3        # roll 未观测
            cov[28] = 1e3        # pitch 未观测
            cov[35] = 0.05       # yaw
        self.pub_odom.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = now.to_msg()
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_br.sendTransform(tf)

    def destroy_node(self):
        self._imu_stop.set()
        if self.emm is not None:
            try:
                self.emm.set_speeds(0, 0, 0, 0)
                self.emm.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ChassisNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
