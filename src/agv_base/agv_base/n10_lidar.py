"""镭神 N10 单线激光雷达 → sensor_msgs/LaserScan（纯 Python，无 PCL）。

协议（官方 Python 例程 + 实测确认）：
    帧头   : A5 5A 3A
    载荷 55 字节:
        [0:2]   转速
        [2:4]   起始角度 (×0.01°)
        [4:52]  16 个点 × (距离高字节, 距离低字节, 光强)   ← 距离单位 mm
        [52:54] 结束角度 (×0.01°)
    串口: 230400 8N1

输出:
    /scan  sensor_msgs/LaserScan，frame_id 默认 laser
    角度范围 -π ~ +π，720 个 bin（0.5°）
"""

import math
import threading
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan

BINS = 720
HEADER = b'\xA5\x5A\x3A'
PAYLOAD = 55
POINTS = 16


class N10Lidar(Node):

    def __init__(self):
        super().__init__('n10_lidar')

        p = self.declare_parameter
        self.port = str(p('port', '/dev/wheeltec_lidar').value)
        self.baudrate = int(p('baudrate', 230400).value)
        self.frame_id = str(p('frame_id', 'laser').value)
        self.range_min = float(p('range_min', 0.03).value)
        self.range_max = float(p('range_max', 12.0).value)
        self.topic = str(p('topic', 'scan').value)
        # 雷达顺时针扫描，ROS 要求逆时针：-1 表示镜像（默认），1 表示不镜像
        self.angle_sign = int(p('angle_sign', -1).value)
        # 雷达安装偏角（弧度）：补偿雷达零度方向与车体正前方的偏差
        self.angle_offset = float(p('angle_offset', 0.0).value)

        self.pub = self.create_publisher(LaserScan, self.topic, 10)
        self.scans = deque(maxlen=3)
        self.stat = {'frames': 0, 'points': 0, 'errors': 0}
        self._bins = [None] * BINS
        self._last_start = -1.0
        self._last_end = None
        self.scan_period = 0.0
        self._stop = threading.Event()

        threading.Thread(target=self._reader, daemon=True).start()
        self.create_timer(0.02, self._publish)     # 50 Hz 排空队列

        self.get_logger().info(
            'N10 雷达启动: %s @ %d, 输出 /%s (frame=%s)'
            % (self.port, self.baudrate, self.topic, self.frame_id))

    # ---------------- 串口线程 ----------------
    def _reader(self):
        import serial
        ser = None
        while not self._stop.is_set():
            if ser is None:
                try:
                    ser = serial.Serial(self.port, self.baudrate, timeout=1.0)
                    ser.reset_input_buffer()
                    self.get_logger().info('串口已打开 %s' % self.port)
                except Exception as e:
                    self.get_logger().warn('打开串口失败: %s' % e, throttle_duration_sec=5.0)
                    time.sleep(2.0)
                    continue

            try:
                buf = ser.read(1)
                if not buf or buf[0] != 0xA5:
                    continue
                b = ser.read(1)
                if len(b) != 1 or b[0] != 0x5A:
                    continue
                b = ser.read(1)
                if len(b) != 1 or b[0] != 0x3A:
                    continue
                data = ser.read(PAYLOAD)
                if len(data) != PAYLOAD:
                    continue
                self._parse(data)
            except Exception as e:
                self.stat['errors'] += 1
                self.get_logger().warn('读串口异常: %s' % e, throttle_duration_sec=5.0)
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
                time.sleep(0.5)

        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _parse(self, d):
        start = (d[2] * 256 + d[3]) / 100.0
        end = (d[52] * 256 + d[53]) / 100.0
        if end < start:
            end += 360.0

        step = (end - start) / POINTS if end > start else 0.0
        self.stat['frames'] += 1

        for i in range(POINTS):
            base = 4 + i * 3
            dist_mm = d[base] * 256 + d[base + 1]
            if dist_mm == 0:
                continue
            rng = dist_mm / 1000.0
            if rng < self.range_min or rng > self.range_max:
                continue
            ang = (start + step * i + math.degrees(self.angle_offset)) % 360.0
            # 雷达顺时针，ROS 逆时针 → 角度取反（与厂商驱动 atan2(-y, x) 等价）
            if self.angle_sign < 0:
                ang = (-ang) % 360.0
            # LaserScan 的 ranges[0] 对应 angle_min(-π)，把 0~360 映射到 -180~180
            a = ang if ang <= 180.0 else ang - 360.0
            idx = int(((a + 180.0) / 360.0) * BINS) % BINS
            self._bins[idx] = rng
            self.stat['points'] += 1

        # 角度回绕 → 一圈结束，发布（回落 >180° 才算，防抖动误触发）
        if self._last_start - start > 180.0:
            if any(v is not None for v in self._bins):
                t_end = self.get_clock().now()
                if self._last_end is not None:
                    dt = (t_end - self._last_end).nanoseconds * 1e-9
                    if 0.05 < dt < 1.0:
                        self.scan_period = (0.8 * self.scan_period + 0.2 * dt
                                            if self.scan_period else dt)
                self._last_end = t_end
                self.scans.append((list(self._bins), t_end))
                self._bins = [None] * BINS
        self._last_start = start

    # ---------------- 发布 ----------------
    def _publish(self):
        if not self.scans:
            return
        bins, t_end = self.scans.popleft()
        # 一圈采集大约经历 period 秒，取中点作为时间戳（车转动时这点很关键）
        from rclpy.duration import Duration
        period = self.scan_period if self.scan_period > 0 else 0.16
        stamp = t_end - Duration(seconds=period / 2.0)

        msg = LaserScan()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = -math.pi
        msg.angle_max = math.pi
        msg.angle_increment = 2.0 * math.pi / BINS
        msg.time_increment = period / BINS
        msg.scan_time = period
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = [float('inf') if r is None else r for r in bins]
        self.pub.publish(msg)

        if self.stat['frames'] % 100 == 0:
            self.get_logger().info(
                '累计 %d 帧, %d 点, 错误 %d'
                % (self.stat['frames'], self.stat['points'], self.stat['errors']))

    def destroy_node(self):
        self._stop.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = N10Lidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
