#!/usr/bin/env python3
"""scan_align：每帧做 Scan-to-Map 配准，输出与地图重合的扫描层。

思路（对应你描述的流程）：
  1. 用 TF map→laser 得到初始位姿猜测
  2. 取地图里所有障碍格中心作为参考点集
  3. 用点到点 ICP 迭代求解修正量 (dx, dy, dθ)
  4. 把修正后的位姿以 TF `map → laser_aligned` 广播出去
  5. 把原扫描的 frame_id 改成 `laser_aligned` 后转发为 /scan_aligned

这样 Foxglove 里把 /scan_aligned 显示出来，它**每帧都与地图精确重合**，
不受 slam_toolbox 位姿修正滞后的影响。

频率：跟随雷达（约 6 Hz），即每来一帧就校准一次。
"""

import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
import tf2_ros


class ScanAlign(Node):
    def __init__(self):
        super().__init__('scan_align')
        p = self.declare_parameter
        self.max_points = int(p('max_points', 120).value)
        self.iters = int(p('iters', 5).value)
        self.max_corr = float(p('max_corr', 0.15).value)   # 最大可信修正 m
        self.max_rot = float(p('max_rot', 0.15).value)     # 最大可信修正 rad
        self.align_frame = str(p('aligned_frame', 'laser_aligned').value)

        self.map_pts = None
        self.map_key = None
        self.fail = 0
        self.ok = 0
        self.n_scan = 0
        self.n_map = 0
        self.n_nomap = 0
        self.n_notf = 0
        self.tf_streak = 0
        self.n_short = 0
        self.omega = 0.0
        self.vx = 0.0
        self._last_yaw = None
        self._last_pos = None
        self._last_t = None

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broad = tf2_ros.TransformBroadcaster(self)

        self.create_subscription(OccupancyGrid, 'map', self.on_map, 1)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.pub = self.create_publisher(LaserScan, 'scan_pre', 10)
        self.get_logger().info(
            'scan_align 启动: 去畸变 + ICP %d 点 × %d 次 → /scan_pre (frame=%s)'
            % (self.max_points, self.iters, self.align_frame))

    # ---------------- 地图障碍点 ----------------
    def on_map(self, msg: OccupancyGrid):
        self.n_map += 1
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec,
               msg.info.width, msg.info.height)
        if key == self.map_key:
            return
        self.map_key = key
        res = msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        W, H = msg.info.width, msg.info.height
        data = msg.data
        pts = []
        for y in range(H):
            base = y * W
            for x in range(W):
                if data[base + x] > 50:
                    pts.append((ox + (x + 0.5) * res, oy + (y + 0.5) * res))
        self.map_pts = np.asarray(pts, dtype=np.float64) if pts else None

    # ---------------- ICP ----------------
    @staticmethod
    def _nn_pairs(A, B, max_d):
        ia, ib = [], []
        for s0 in range(0, len(B), 64):
            blk = B[s0:s0 + 64]
            D = ((blk[:, None, :] - A[None, :, :]) ** 2).sum(axis=2)
            idx = D.argmin(axis=1)
            dmin = D[np.arange(len(blk)), idx]
            m = dmin < max_d * max_d
            ia.extend(idx[m].tolist())
            ib.extend((np.arange(len(blk))[m] + s0).tolist())
        return np.array(ia, dtype=int), np.array(ib, dtype=int)

    def _icp(self, ref, cur):
        R = np.eye(2); t = np.zeros(2)
        for _ in range(self.iters):
            moved = cur @ R.T + t
            ia, ib = self._nn_pairs(ref, moved, self.max_corr)
            if len(ia) < 12:
                break
            A, B = ref[ia], moved[ib]
            ca, cb = A.mean(0), B.mean(0)
            U, _, Vt = np.linalg.svd((B - cb).T @ (A - ca))
            Rk = Vt.T @ U.T
            if np.linalg.det(Rk) < 0:
                Vt[-1] *= -1
                Rk = Vt.T @ U.T
            tk = ca - Rk @ cb
            R = Rk @ R
            t = Rk @ t + tk
        return float(t[0]), float(t[1]), math.atan2(R[1, 0], R[0, 0])

    # ---------------- 主回调 ----------------
    def _update_motion(self, stamp):
        """用 odom→base_link 估计 ω 和 v（用于去畸变）。"""
        try:
            tr = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
        except Exception:
            return
        q = tr.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        pos = (tr.transform.translation.x, tr.transform.translation.y)
        if self._last_yaw is not None and self._last_t is not None:
            dt = stamp - self._last_t
            if 1e-3 < dt < 0.5:
                dyaw = math.atan2(math.sin(yaw - self._last_yaw),
                                  math.cos(yaw - self._last_yaw))
                self.omega = 0.6 * self.omega + 0.4 * (dyaw / dt)
                dist = math.hypot(pos[0] - self._last_pos[0], pos[1] - self._last_pos[1])
                self.vx = 0.6 * self.vx + 0.4 * (dist / dt)
        self._last_yaw, self._last_pos, self._last_t = yaw, pos, stamp

    def on_scan(self, msg: LaserScan):
        self.n_scan += 1
        if (self.n_scan % 60) == 0:
            self.get_logger().info(
                '状态: 收到扫描 %d, 收到地图 %d, 无地图(直通) %d, TF失败 %d, 点太少 %d, ICP成功 %d 失败 %d'
                % (self.n_scan, self.n_map, self.n_nomap, self.n_notf,
                   self.n_short, self.ok, self.fail))
        # 启动引导：还没有地图时先原样转发，让 slam 先把地图建出来
        if self.map_pts is None or len(self.map_pts) < 12:
            self.n_nomap += 1
            out = LaserScan()
            out.header = msg.header
            out.header.stamp = self.get_clock().now().to_msg()   # 用当前时间，保证 TF 已存在
            out.angle_min = msg.angle_min
            out.angle_max = msg.angle_max
            out.angle_increment = msg.angle_increment
            out.time_increment = 0.0
            out.scan_time = msg.scan_time
            out.range_min = msg.range_min
            out.range_max = msg.range_max
            out.ranges = msg.ranges
            out.intensities = []
            self.pub.publish(out)
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._update_motion(stamp)

        # ---------- ① 去畸变 ----------
        r = np.asarray(msg.ranges, dtype=np.float32)
        n = len(r)
        ang = msg.angle_min + np.arange(n) * msg.angle_increment
        ok = np.isfinite(r) & (r > 0.15) & (r < 12.0)
        ang, rr = ang[ok], r[ok]
        if len(rr) < 20:
            self.n_short += 1
            return
        xs = rr * np.cos(ang)
        ys = rr * np.sin(ang)
        dt_bin = msg.time_increment if msg.time_increment > 0 else 0.0
        if dt_bin > 0 and (abs(self.omega) > 0.03 or abs(self.vx) > 0.05):
            dt_i = (np.flatnonzero(ok) - n / 2.0) * dt_bin
            xs = xs - self.vx * dt_i
            a = -self.omega * dt_i
            ca, sa = np.cos(a), np.sin(a)
            xs, ys = ca * xs - sa * ys, sa * xs + ca * ys

        # ---------- ② 初始位姿（TF map→laser） ----------
        try:
            tr = self.tf_buffer.lookup_transform('map', msg.header.frame_id,
                                                 rclpy.time.Time())
        except Exception as e:
            self.n_notf += 1
            self.fail += 1
            self.tf_streak += 1
            # 连续失败 → TF 订阅可能失联，重建监听器自愈
            if self.tf_streak >= 20:
                self.get_logger().warn(
                    'TF 连续失败 %d 次，重建 TF 监听器' % self.tf_streak)
                try:
                    old = getattr(self, 'tf_listener', None)
                    if old is not None:
                        old.__del__()
                except Exception:
                    pass
                self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
                self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
                self.tf_streak = 0
            else:
                self.get_logger().warn('TF 查询失败(%d): %s'
                                       % (self.tf_streak, str(e)[:80]),
                                       throttle_duration_sec=5.0)
            return
        self.tf_streak = 0
        tx = tr.transform.translation.x
        ty = tr.transform.translation.y
        q = tr.transform.rotation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        P = np.stack([tx + math.cos(th) * xs - math.sin(th) * ys,
                      ty + math.sin(th) * xs + math.cos(th) * ys], axis=1)
        step = max(1, len(P) // self.max_points)
        cur = P[::step]
        ref = self.map_pts[::max(1, len(self.map_pts) // self.max_points)]

        # ---------- ③ ICP 修正 ----------
        dx, dy, dth = self._icp(ref, cur)
        if abs(dx) > self.max_corr or abs(dy) > self.max_corr or abs(dth) > self.max_rot:
            dx = dy = dth = 0.0
            self.fail += 1
        else:
            self.ok += 1

        out_th = th + dth
        out_x = tx + dx
        out_y = ty + dy

        # ---------- ④ 修正后的位姿转成 odom→laser_fixed 的 TF ----------
        # slam_toolbox 用 odom→<scan frame> 做初始猜测，这样校准在建图之前生效
        try:
            to = self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            ox_, oy_ = to.transform.translation.x, to.transform.translation.y
            qo = to.transform.rotation
            oth = math.atan2(2 * (qo.w * qo.z + qo.x * qo.y),
                             1 - 2 * (qo.y * qo.y + qo.z * qo.z))
            # T_odom_fixed = inv(T_map_odom) * T_map_fixed
            cos_o, sin_o = math.cos(-oth), math.sin(-oth)
            px = out_x - ox_
            py = out_y - oy_
            fx = cos_o * px - sin_o * py
            fy = sin_o * px + cos_o * py
            fth = out_th - oth
        except Exception:
            self.fail += 1
            return

        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = self.align_frame
        tf.transform.translation.x = fx
        tf.transform.translation.y = fy
        tf.transform.rotation.z = math.sin(fth / 2)
        tf.transform.rotation.w = math.cos(fth / 2)
        self.tf_broad.sendTransform(tf)

        # ---------- ⑤ 重新分箱并发布给 slam ----------
        ang_new = np.arctan2(ys, xs)
        rr_new = np.hypot(xs, ys)
        bins = 720
        out_bins = np.full(bins, np.inf, dtype=np.float32)
        bi = ((ang_new + math.pi) / (2 * math.pi) * bins).astype(np.int32) % bins
        np.minimum.at(out_bins, bi, rr_new.astype(np.float32))

        out = LaserScan()
        out.header = msg.header
        out.header.stamp = self.get_clock().now().to_msg()   # 用当前时间，保证 TF 已存在
        out.header.frame_id = self.align_frame
        out.angle_min = -math.pi
        out.angle_max = math.pi
        out.angle_increment = 2 * math.pi / bins
        out.time_increment = 0.0
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = out_bins.tolist()
        out.intensities = []
        self.pub.publish(out)

        if (self.ok + self.fail) % 60 < 6:
            self.get_logger().info(
                '配准: 成功 %d 失败 %d, 修正 dx=%+.1fcm dy=%+.1fcm dθ=%+.2f°'
                % (self.ok, self.fail, dx * 100, dy * 100, math.degrees(dth)),
                throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = ScanAlign()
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
