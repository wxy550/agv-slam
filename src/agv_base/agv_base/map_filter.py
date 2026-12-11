#!/usr/bin/env python3
"""带投票机制的占据栅格建图节点。

每个栅格维护两个计数：
    obs  : 该栅格被"观测"到的次数（射线穿过 = 看到空地；命中 = 看到障碍）
    hit  : 其中判定为障碍的次数

判定规则（用户需求）：
    - 只有 hit * 2 >= obs 且 hit >= min_hit 才标为障碍
    - 即"出现在一半以下扫描中"的噪点自动被剔除
    - obs - hit 占多数 → 标为空闲
    - 没有任何观测 → 未知

位姿来自 TF map→laser：
    chassis_node 融合了编码器 + 陀螺仪（转弯时信陀螺仪）
    slam_toolbox 做扫描匹配，修正 map→odom
    两者合起来的位姿就是"IMU + 地图偏移自动调整"的结果

输出：/map_clean (nav_msgs/OccupancyGrid)
"""

import math
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
import tf2_ros


class MapFilter(Node):
    def __init__(self):
        super().__init__('map_filter')
        p = self.declare_parameter
        self.res = float(p('resolution', 0.05).value)
        self.min_hit = int(p('min_hit', 2).value)        # 至少命中几次才算障碍
        self.ray_step = float(p('ray_step', 0.10).value)  # 射线采样步长 (m)
        self.point_step = int(p('point_step', 2).value)   # 每隔几个雷达点投一票
        self.max_range = float(p('max_range', 8.0).value)
        self.pub_period = float(p('publish_period', 1.0).value)

        self.tf_fallback = 0
        self.tf_fail = 0
        self._omega = 0.0
        self._last_yaw = None
        self._last_yaw_t = None
        self.obs = {}   # (ix,iy) -> 观测次数
        self.hit = {}   # (ix,iy) -> 命中次数
        self.bounds = [0, 0, 0, 0]   # ix0, iy0, ix1, iy1
        self.last_pub = 0.0

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.pub = self.create_publisher(OccupancyGrid, 'map_clean', 1)
        self.get_logger().info(
            '投票建图节点启动: res=%.2fm min_hit=%d 步长=%.2fm' %
            (self.res, self.min_hit, self.ray_step))

    # ------------------------------------------------------------
    def _to_index(self, x, y):
        return int(math.floor(x / self.res)), int(math.floor(y / self.res))

    def on_scan(self, msg: LaserScan):
        # 先用扫描时间戳查（最准）；查不到退回“最新可用”并记录
        tr = None
        try:
            tr = self.tf_buffer.lookup_transform('map', msg.header.frame_id,
                                                 msg.header.stamp)
        except Exception:
            try:
                tr = self.tf_buffer.lookup_transform('map', msg.header.frame_id,
                                                     rclpy.time.Time())
                self.tf_fallback += 1
            except Exception:
                self.tf_fail += 1
                return
        t = tr.transform.translation
        q = tr.transform.rotation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        cx, cy = float(t.x), float(t.y)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # 角速度估计 + 逐点去畸变（高速旋转时单帧扫描会扭曲）
        if self._last_yaw is not None:
            dt = stamp - self._last_yaw_t
            if 1e-3 < dt < 0.5:
                dyaw = math.atan2(math.sin(th - self._last_yaw),
                                  math.cos(th - self._last_yaw))
                self._omega = 0.7 * self._omega + 0.3 * (dyaw / dt)
        self._last_yaw, self._last_yaw_t = th, stamp
        omega = self._omega
        dt_bin = msg.time_increment if msg.time_increment > 0 else 0.0
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        n = len(ranges)
        n_all = n
        idx = np.arange(0, n, max(self.point_step, 1))
        angles = msg.angle_min + idx * msg.angle_increment
        rr = ranges[idx]
        ok = np.isfinite(rr) & (rr > 0.15) & (rr < self.max_range)
        angles, rr = angles[ok], rr[ok]
        if dt_bin > 0 and abs(omega) > 0.05:
            # 每个点按采集时刻相对帧中点反向旋转
            ang_idx = idx[ok]
            angles = angles + (-omega * ((ang_idx - n_all / 2.0) * dt_bin))

        step = self.ray_step
        for a, r in zip(angles.tolist(), rr.tolist()):
            wx = cx + r * math.cos(th + a)
            wy = cy + r * math.sin(th + a)
            # 射线上的空地
            steps = int(r / step)
            for k in range(1, steps):
                d = k * step
                xi, yi = self._to_index(cx + d * math.cos(th + a),
                                        cy + d * math.sin(th + a))
                self.obs[(xi, yi)] = self.obs.get((xi, yi), 0) + 1
            # 端点 = 障碍
            xi, yi = self._to_index(wx, wy)
            self.obs[(xi, yi)] = self.obs.get((xi, yi), 0) + 1
            self.hit[(xi, yi)] = self.hit.get((xi, yi), 0) + 1
            # 更新包围盒
            b = self.bounds
            if xi < b[0]: b[0] = xi
            if yi < b[1]: b[1] = yi
            if xi > b[2]: b[2] = xi
            if yi > b[3]: b[3] = yi

        now = time.time()
        if now - self.last_pub >= self.pub_period:
            self.last_pub = now
            self.publish_map()

    # ------------------------------------------------------------
    def publish_map(self):
        if not self.obs:
            return
        b = self.bounds
        w = b[2] - b[0] + 1
        h = b[3] - b[1] + 1
        if w <= 0 or h <= 0 or w * h > 4_000_000:   # 防御：地图失控时跳过
            return
        data = np.full(w * h, -1, dtype=np.int8)
        occ = 0
        for (xi, yi), o in self.obs.items():
            if o <= 0:
                continue
            vx, vy = xi - b[0], yi - b[1]
            if not (0 <= vx < w and 0 <= vy < h):
                continue
            hits = self.hit.get((xi, yi), 0)
            i = vy * w + vx
            if hits * 2 >= o and hits >= self.min_hit:
                data[i] = 100          # 障碍：出现次数 ≥ 一半
                occ += 1
            else:
                data[i] = 0            # 空地（含"不足一半被剔除"的点）

        m = OccupancyGrid()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.info.resolution = self.res
        m.info.width = w
        m.info.height = h
        m.info.origin.position.x = b[0] * self.res
        m.info.origin.position.y = b[1] * self.res
        m.info.origin.orientation.w = 1.0
        m.data = data.tolist()
        self.pub.publish(m)
        self.get_logger().info(
            '地图 %dx%d, 障碍 %d, 观测格 %d, TF回退 %d, TF失败 %d'
            % (w, h, occ, len(self.obs), self.tf_fallback, self.tf_fail),
            throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = MapFilter()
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
