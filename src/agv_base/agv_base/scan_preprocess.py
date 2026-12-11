#!/usr/bin/env python3
"""扫描预处理：畸变校正 + 降采样 + 离群点剔除。

对应 Scan-to-Map 配准流程的第 1、2 步：

  ① 畸变校正：雷达一圈约 160 ms，期间车体在转动/平移。
     用 TF 估计角速度 ω 与线速度 v，把每个点按它自己的采集时刻
     （time_increment × 序号）反算回「帧中点」时刻的车体坐标系。
  ② 离群点剔除：孤立噪点（前后邻点距离都突变）去掉。
  ③ 重新均匀分箱：LaserScan 要求角度均匀，把去畸变后的点重新放回
     等间隔的角度箱里（每箱取最近点），保持消息合法。

输出 /scan_pre，给 slam_toolbox 使用。
"""

import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import tf2_ros


class ScanPreprocess(Node):
    def __init__(self):
        super().__init__('scan_preprocess')
        p = self.declare_parameter
        self.bins = int(p('bins', 720).value)
        self.outlier_gap = float(p('outlier_gap', 0.30).value)
        self.max_range = float(p('max_range', 12.0).value)
        self.min_range = float(p('min_range', 0.15).value)
        self.deskew_on = bool(p('deskew', True).value)

        self.omega = 0.0
        self.vx = 0.0
        self.last_yaw = None
        self.last_pos = None
        self.last_t = None
        self.n_in = 0
        self.n_out = 0

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.pub = self.create_publisher(LaserScan, 'scan_pre', 10)
        self.get_logger().info(
            '扫描预处理: bins=%d 离群阈值=%.2fm 去畸变=%s'
            % (self.bins, self.outlier_gap, self.deskew_on))

    # ------------------------------------------------------------
    def _update_motion(self, stamp):
        try:
            tr = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
        except Exception:
            return
        q = tr.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        pos = (tr.transform.translation.x, tr.transform.translation.y)
        if self.last_yaw is not None and self.last_t is not None:
            dt = stamp - self.last_t
            if 1e-3 < dt < 0.5:
                dyaw = math.atan2(math.sin(yaw - self.last_yaw), math.cos(yaw - self.last_yaw))
                self.omega = 0.6 * self.omega + 0.4 * (dyaw / dt)
                dist = math.hypot(pos[0] - self.last_pos[0], pos[1] - self.last_pos[1])
                self.vx = 0.6 * self.vx + 0.4 * (dist / dt)
        self.last_yaw, self.last_pos, self.last_t = yaw, pos, stamp

    def on_scan(self, msg: LaserScan):
        n = len(msg.ranges)
        if n == 0:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._update_motion(stamp)

        r = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + np.arange(n) * msg.angle_increment
        ok = np.isfinite(r) & (r > self.min_range) & (r < self.max_range)
        ang, rr = ang[ok], r[ok]
        if len(ang) < 10:
            return

        xs = rr * np.cos(ang)
        ys = rr * np.sin(ang)

        # ① 去畸变：把点还原到帧中点时刻的车体坐标系
        if self.deskew_on and (abs(self.omega) > 0.03 or abs(self.vx) > 0.05):
            dt_bin = msg.time_increment if msg.time_increment > 0 else 0.0
            if dt_bin > 0:
                dt_i = (np.arange(n)[ok] - n / 2.0) * dt_bin
                xs = xs - self.vx * dt_i          # 平移补偿
                a = -self.omega * dt_i            # 旋转补偿
                ca, sa = np.cos(a), np.sin(a)
                xs, ys = ca * xs - sa * ys, sa * xs + ca * ys

        # ② 离群点剔除：前后邻点都突变 → 孤立点
        if self.outlier_gap > 0 and len(rr) > 4:
            rr2 = np.hypot(xs, ys)
            d = np.abs(np.diff(rr2))
            bad = np.zeros(len(rr2), dtype=bool)
            bad[1:-1] = (d[:-1] > self.outlier_gap) & (d[1:] > self.outlier_gap)
            xs, ys = xs[~bad], ys[~bad]

        # ③ 重新均匀分箱
        ang_new = np.arctan2(ys, xs)
        rr_new = np.hypot(xs, ys)
        keep = (rr_new > self.min_range) & (rr_new < self.max_range)
        ang_new, rr_new = ang_new[keep], rr_new[keep]
        if len(ang_new) < 10:
            return

        out_bins = np.full(self.bins, np.inf, dtype=np.float32)
        bi = ((ang_new + math.pi) / (2 * math.pi) * self.bins).astype(np.int32) % self.bins
        np.minimum.at(out_bins, bi, rr_new.astype(np.float32))

        out = LaserScan()
        out.header = msg.header
        out.angle_min = -math.pi
        out.angle_max = math.pi
        out.angle_increment = 2 * math.pi / self.bins
        out.time_increment = 0.0
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = out_bins.tolist()
        out.intensities = []
        self.pub.publish(out)

        self.n_in += n
        self.n_out += int(np.isfinite(out_bins).sum())
        self.get_logger().info(
            '预处理: 输入 %d → 输出 %d 点, ω=%+.2f rad/s v=%.2f m/s'
            % (n, int(np.isfinite(out_bins).sum()), self.omega, self.vx),
            throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = ScanPreprocess()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
