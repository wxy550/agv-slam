#!/usr/bin/env python3
"""scan_align：去畸变 + 相关扫描匹配（correlative scan matcher），输出与地图重合的扫描层。

定位方式参考 chuyun_navigation2 的 correlative_scan_matcher：
  - 在里程计预测位姿附近做【限定窗口】搜索：平移 ±0.20 m，旋转 ±0.16 rad
  - 粗搜 0.05 m / 0.04 rad → 逐级细化到 0.01 m / 0.01 rad
  - 似然场评分（sigma 0.10）+ 覆盖度权重 + 里程计先验惩罚
  - 接受条件：likelihood ≥ 0.32 且有效点比例 ≥ 0.45
  - 修正增益 0.35：corrected = predicted + 0.35 * (matched - predicted)
  - 匹配不上就保持预测位姿（不会像点到点 ICP 那样返回 0 / 贴到对面墙）

输出：
  /scan /scan_pre  （frame = laser_aligned，与地图重合）
  TF odom → laser_aligned
  /scan_pose       （map 下的 laser 位姿，pose_feed 回灌 AMCL 用）

/relocalize (std_msgs/Bool) 触发全图粗搜 + 局部细化（网页“重新定位”按钮）。
"""

import json
import math
import time

import numpy as np
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import tf2_ros


def _norm(a):
    return math.atan2(math.sin(a), math.cos(a))


class ScanAlign(Node):
    def __init__(self):
        super().__init__('scan_align')
        p = self.declare_parameter

        # ---- 相关扫描匹配参数（chuyun 风格） ----
        self.search_translation = float(p('search_translation', 0.20).value)
        self.search_rotation = float(p('search_rotation', 0.16).value)
        self.coarse_translation_step = float(p('coarse_translation_step', 0.05).value)
        self.coarse_rotation_step = float(p('coarse_rotation_step', 0.04).value)
        self.fine_translation_step = float(p('fine_translation_step', 0.01).value)
        self.fine_rotation_step = float(p('fine_rotation_step', 0.01).value)
        self.likelihood_sigma = float(p('likelihood_sigma', 0.10).value)
        self.minimum_score = float(p('minimum_score', 0.32).value)
        self.minimum_valid_fraction = float(p('minimum_valid_fraction', 0.45).value)
        self.prior_weight = float(p('prior_weight', 0.025).value)
        self.correction_gain = float(p('correction_gain', 0.35).value)
        self.minimum_points = int(p('minimum_points', 25).value)
        self.maximum_points = int(p('maximum_points', 160).value)
        self.use_match = bool(p('use_match', True).value)
        self.use_deskew = bool(p('use_deskew', True).value)
        # 处理频率上限（Hz）：雷达 6 Hz，设 3 就隔一帧处理一次，降低 CPU 负载
        self.process_hz = float(p('process_hz', 0.0).value)
        self._last_proc_stamp = None
        self.align_frame = str(p('aligned_frame', 'laser_aligned').value)
        # 导航模式：由本节点直接发布 map→odom（chuyun 做法），位姿随 odom 实时合成
        self.publish_map_to_odom = bool(p('publish_map_to_odom', False).value)
        self.lidar_yaw = float(p('lidar_yaw', -2.407).value)
        self.initial_x = float(p('initial_x', 0.0).value)
        self.initial_y = float(p('initial_y', 0.0).value)
        self.initial_yaw = float(p('initial_yaw', 0.0).value)
        self.auto_reloc_idle = float(p('auto_reloc_idle_s', 0.0).value)
        self.auto_reloc_interval = float(p('auto_reloc_interval_s', 5.0).value)
        self.nav_state = ''

        self.map_pts = None
        self._dd = None
        self._meta = None          # (ox, oy, res, W, H)
        self.free_pts = []
        self._mm = None            # (x, y, th, odom_x, odom_y, odom_th, stamp)
        self._do_reloc = False
        self.map_key = None
        self.fail = 0
        self.ok = 0
        self.n_scan = 0
        self.n_map = 0
        self.n_nomap = 0
        self.n_notf = 0
        self.n_short = 0
        self.omega = 0.0
        self.vx = 0.0
        self._prof = [0.0, 0.0, 0.0, 0.0, 0]
        self._last_yaw = None
        self._idle_since = time.time()
        self._last_reloc_t = time.time()
        self._prev_ob = None
        self._last_pos = None
        self._last_t = None

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broad = tf2_ros.TransformBroadcaster(self)

        # 两种 QoS 都订：导航模式 map_server 是 transient_local，建图模式 slam_toolbox 可能是 volatile
        self.create_subscription(OccupancyGrid, 'map', self.on_map, 1)
        self.create_subscription(
            OccupancyGrid, 'map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        # 队列深度 1：处理慢时旧帧直接丢弃，避免积压后一直用 2 秒前的扫描
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan_in, 1)
        self.create_subscription(Bool, '/relocalize', self.on_relocalize, 10)
        self.create_subscription(String, 'nav_status', self.on_nav_state, 5)
        self._pending = None
        self._proc_avg = 0.0
        self._proc_max = 0.0
        self._age_avg = 0.0
        self._n_proc = 0
        self._n_dropped = 0
        self.create_timer(0.02, self._process_latest)
        self.pub = self.create_publisher(LaserScan, 'scan_pre', 10)
        self.pub_pose = self.create_publisher(PoseStamped, 'scan_pose', 10)
        self.pub_scan = self.create_publisher(LaserScan, 'scan', 10)
        self.get_logger().info(
            'scan_align 启动: 去畸变 + 相关扫描匹配 (±%.2fm / ±%.2frad, gain %.2f) → /scan_pre (frame=%s)'
            % (self.search_translation, self.search_rotation, self.correction_gain, self.align_frame))

    # ---------------- 地图：障碍点 + 距离场 + 空闲候选 ----------------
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
        occ = np.zeros((H, W), dtype=bool)
        pts = []
        free = []
        for y in range(H):
            base = y * W
            for x in range(W):
                v = data[base + x]
                if v > 50:
                    occ[y, x] = True
                    pts.append((ox + (x + 0.5) * res, oy + (y + 0.5) * res))
                elif v == 0 and (x % 4 == 0) and (y % 4 == 0):
                    free.append((ox + (x + 0.5) * res, oy + (y + 0.5) * res))
        self.map_pts = np.asarray(pts, dtype=np.float64) if pts else None
        self.free_pts = free
        # 已知区域掩码：未知格（切口区域）不参与匹配，否则会牵引扫描落到假位姿
        self._known = np.zeros((H, W), dtype=bool)
        for y in range(H):
            base = y * W
            for x in range(W):
                if data[base + x] >= 0:
                    self._known[y, x] = True
        # 距离场（单位：格）
        dd = np.where(occ, 0.0, 1e9).astype(np.float32)
        for i in range(H):
            for j in range(W):
                v = dd[i, j]
                if j > 0:
                    v = min(v, dd[i, j - 1] + 1)
                if i > 0:
                    v = min(v, dd[i - 1, j] + 1)
                dd[i, j] = v
        for i in range(H - 1, -1, -1):
            for j in range(W - 1, -1, -1):
                v = dd[i, j]
                if j < W - 1:
                    v = min(v, dd[i, j + 1] + 1)
                if i < H - 1:
                    v = min(v, dd[i + 1, j] + 1)
                dd[i, j] = v
        self._dd = dd
        self._meta = (ox, oy, res, W, H)

    # ---------------- 评分 ----------------
    def _score(self, poses, pts, pred, prior=True):
        """poses: (K,3) 候选位姿；pts: (N,2) 激光点；pred: 预测位姿。返回 (lik, vf, obj)。"""
        ox, oy, res, W, H = self._meta
        dd = self._dd
        c = np.cos(poses[:, 2])[:, None]
        s = np.sin(poses[:, 2])[:, None]
        X = poses[:, 0:1] + c * pts[None, :, 0] - s * pts[None, :, 1]
        Y = poses[:, 1:2] + s * pts[None, :, 0] + c * pts[None, :, 1]
        ix = ((X - ox) / res).astype(np.int32)
        iy = ((Y - oy) / res).astype(np.int32)
        inb = (ix >= 0) & (iy >= 0) & (ix < W) & (iy < H)
        if getattr(self, '_known', None) is not None:
            iy_c = np.clip(iy, 0, H - 1)
            ix_c = np.clip(ix, 0, W - 1)
            ok = inb & self._known[iy_c, ix_c]
        else:
            ok = inb
        d = np.full(X.shape, 30.0, dtype=np.float32)
        d[ok] = dd[iy[ok], ix[ok]] * res
        sig = self.likelihood_sigma
        lik = np.exp(-(d * d) / (2.0 * sig * sig)) * ok
        valid = ok.sum(axis=1)
        n = max(1, len(pts))
        lsum = lik.sum(axis=1) / np.maximum(valid, 1)
        vf = valid / n
        # 先验惩罚（偏离预测越多越扣分）
        dx = (poses[:, 0] - pred[0]) / max(0.01, self.search_translation)
        dy = (poses[:, 1] - pred[1]) / max(0.01, self.search_translation)
        dyaw = np.arctan2(np.sin(poses[:, 2] - pred[2]),
                          np.cos(poses[:, 2] - pred[2])) / max(0.01, self.search_rotation)
        obj = lsum * (0.5 + 0.5 * vf)
        if prior:
            obj = obj - self.prior_weight * (dx * dx + dy * dy + dyaw * dyaw)
        accepted = (valid >= self.minimum_points) & (vf >= self.minimum_valid_fraction)
        obj = np.where(accepted, obj, -1e9)
        lsum = np.where(accepted, lsum, 0.0)
        return lsum, vf, obj

    def _match(self, pred, pts):
        """在预测附近做限定窗口匹配（粗搜+细化）。返回 (matched, score, vf, accepted)。"""
        if len(pts) < self.minimum_points:
            return None, 0.0, 0.0, False
        step_t = max(0.005, self.coarse_translation_step)
        step_r = max(0.002, self.coarse_rotation_step)
        nt = int(math.ceil(self.search_translation / step_t))
        nr = int(math.ceil(self.search_rotation / step_r))
        offs = []
        for ix in range(-nt, nt + 1):
            for iy in range(-nt, nt + 1):
                for ir in range(-nr, nr + 1):
                    offs.append((ix * step_t, iy * step_t, ir * step_r))
        offs = np.array(offs)
        poses = np.empty((len(offs), 3))
        poses[:, 0] = pred[0] + offs[:, 0]
        poses[:, 1] = pred[1] + offs[:, 1]
        poses[:, 2] = pred[2] + offs[:, 2]
        lik, vf, obj = self._score(poses, pts, pred)
        k = int(np.argmax(obj))
        best = poses[k].copy()
        best_score = float(lik[k])
        best_vf = float(vf[k])
        # 逐级细化
        tr_step = step_t * 0.5
        rot_step = step_r * 0.5
        while tr_step >= self.fine_translation_step or rot_step >= self.fine_rotation_step:
            tr_step = max(tr_step, self.fine_translation_step)
            rot_step = max(rot_step, self.fine_rotation_step)
            center = best.copy()
            offs = []
            for a in (-1, 0, 1):
                for b in (-1, 0, 1):
                    for g in (-1, 0, 1):
                        offs.append((a * tr_step, b * tr_step, g * rot_step))
            offs = np.array(offs)
            cand = np.empty((len(offs), 3))
            cand[:, 0] = center[0] + offs[:, 0]
            cand[:, 1] = center[1] + offs[:, 1]
            cand[:, 2] = center[2] + offs[:, 2]
            # 限制在预测的 1.5 倍窗口内
            keep = ((np.abs(cand[:, 0] - pred[0]) <= self.search_translation * 1.5) &
                    (np.abs(cand[:, 1] - pred[1]) <= self.search_translation * 1.5) &
                    (np.abs(np.array([_norm(c - pred[2]) for c in cand[:, 2]])) <= self.search_rotation * 1.5))
            cand = cand[keep]
            if len(cand) == 0:
                break
            lik, vf, obj = self._score(cand, pts, pred)
            k = int(np.argmax(obj))
            if obj[k] > -1e8:
                best = cand[k].copy()
                best_score = float(lik[k])
                best_vf = float(vf[k])
            if tr_step <= self.fine_translation_step and rot_step <= self.fine_rotation_step:
                break
            tr_step = max(self.fine_translation_step, tr_step * 0.5)
            rot_step = max(self.fine_rotation_step, rot_step * 0.5)
        accepted = best_score >= self.minimum_score and best_vf >= self.minimum_valid_fraction
        return best, best_score, best_vf, accepted

    # ---------------- 全图重新定位（网页按钮） ----------------
    def on_nav_state(self, msg):
        try:
            self.nav_state = json.loads(msg.data).get('state', '')
        except Exception:
            self.nav_state = ''

    def on_relocalize(self, msg):
        if msg.data:
            self._do_reloc = True
            self._last_reloc_t = time.time()
            self.get_logger().info('收到重新定位请求')

    def _global_reloc(self, pts, pred):
        if self._meta is None or not self.free_pts or len(pts) < self.minimum_points:
            return None, 0.0
        yaws = np.radians(np.arange(0, 360, 10))
        base = np.array([[fx, fy, 0.0] for (fx, fy) in self.free_pts])
        poses = np.repeat(base, len(yaws), axis=0)
        poses[:, 2] = np.tile(yaws, len(self.free_pts))
        # 先粗评（不加先验：全图搜索 pred 无意义，用统一的高先验权重会误伤）
        zero = np.array([0.0, 0.0, 0.0])
        lik, vf, obj = self._score(poses, pts, zero, prior=False)
        k = int(np.argmax(obj))
        top = np.argsort(-obj)[:4]
        best = None
        best_obj = -1.0
        for idx in top:
            p0 = poses[idx].copy()
            # 用局部匹配细化（±0.20 m / ±0.16 rad）
            m, sc, v, acc = self._match(p0, pts)
            if m is None:
                continue
            # 用“似然 × 覆盖率”的目标函数比较，避免覆盖低但似然略高的错解胜出
            obj = sc * (0.5 + 0.5 * v)
            if acc and obj > best_obj:
                best_obj = obj
                best = (m, sc, v)
        if best is None:
            self.get_logger().info('重新定位失败: 没有可用匹配')
            return None, 0.0
        m, sc, v = best
        self.get_logger().info('重新定位结果: (%.2f, %.2f) yaw=%.0f° score=%.2f coverage=%.2f obj=%.2f'
                               % (m[0], m[1], math.degrees(m[2]), sc, v, best_obj))
        return m, sc

    # ---------------- 运动估计（去畸变用） ----------------
    def _update_motion(self, stamp):
        # 用扫描时刻的 odom→base（而不是“最新”），速度/角速度才与扫描周期对齐
        try:
            tr = self.tf_buffer.lookup_transform(
                'odom', 'base_link',
                rclpy.time.Time(nanoseconds=int(stamp * 1e9)))
        except Exception:
            return
        q = tr.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        pos = (tr.transform.translation.x, tr.transform.translation.y)
        if self._last_yaw is not None and self._last_t is not None:
            dt = stamp - self._last_t
            if 1e-3 < dt < 0.5:
                dyaw = _norm(yaw - self._last_yaw)
                self.omega = 0.6 * self.omega + 0.4 * (dyaw / dt)
                ddx = pos[0] - self._last_pos[0]
                ddy = pos[1] - self._last_pos[1]
                yaw_mid = self._last_yaw + 0.5 * dyaw
                signed = ddx * math.cos(yaw_mid) + ddy * math.sin(yaw_mid)
                self.vx = 0.6 * self.vx + 0.4 * (signed / dt)
        self._last_yaw, self._last_pos, self._last_t = yaw, pos, stamp

    def on_scan_in(self, msg: LaserScan):
        if self._pending is not None:
            self._n_dropped += 1
        self._pending = msg

    def _process_latest(self):
        if self._pending is None:
            return
        msg = self._pending
        self._pending = None
        if self.process_hz > 0:
            st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self._last_proc_stamp is not None and (st - self._last_proc_stamp) < (1.0 / self.process_hz - 0.02):
                return
            self._last_proc_stamp = st
        t0 = time.time()
        try:
            self.on_scan(msg)
        except Exception as e:
            self.get_logger().warn('scan_align 处理异常: %s' % e, throttle_duration_sec=5.0)
        dt = time.time() - t0
        age = t0 - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self._n_proc += 1
        self._proc_avg = 0.9 * self._proc_avg + 0.1 * dt if self._proc_avg else dt
        self._age_avg = 0.9 * self._age_avg + 0.1 * age if self._age_avg else age
        self._proc_max = max(self._proc_max, dt)
        if self._n_proc % 80 == 0:
            if self._prof[4] > 0:
                n_ = self._prof[4]
                self.get_logger().info('分段耗时: 去畸变 %.0f ms, 预测 %.0f ms, 匹配 %.0f ms, 发布 %.0f ms (n=%d)' % (
                    self._prof[0] / n_ * 1000, self._prof[1] / n_ * 1000, self._prof[2] / n_ * 1000,
                    self._prof[3] / n_ * 1000, n_))
                self._prof = [0.0, 0.0, 0.0, 0.0, 0]
            self.get_logger().info(
                '频率: 处理 %d 帧, 丢 %d 帧, 耗时 %.0f ms(最大 %.0f), 扫描延迟 %.0f ms'
                % (self._n_proc, self._n_dropped, self._proc_avg * 1000,
                   self._proc_max * 1000, self._age_avg * 1000),
                throttle_duration_sec=5.0)

    def _publish_passthrough(self, msg):
        out = LaserScan()
        out.header = msg.header
        out.header.stamp = self.get_clock().now().to_msg()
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
        self.pub_scan.publish(out)

    def on_scan(self, msg: LaserScan):
        self.n_scan += 1
        _t_a = time.time()
        if (self.n_scan % 60) == 0:
            self.get_logger().info(
                '状态: 收到扫描 %d, 收到地图 %d, 无地图 %d, TF失败 %d, 点太少 %d, 匹配成功 %d 失败 %d'
                % (self.n_scan, self.n_map, self.n_nomap, self.n_notf,
                   self.n_short, self.ok, self.fail))
        # 启动引导：还没有地图时先原样转发
        if self.map_pts is None or len(self.map_pts) < 12 or self._dd is None:
            self.n_nomap += 1
            self._publish_passthrough(msg)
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
        if self.use_deskew and dt_bin > 0 and (abs(self.omega) > 0.03 or abs(self.vx) > 0.05):
            dt_i = (np.flatnonzero(ok) - n / 2.0) * dt_bin
            xs = xs - self.vx * dt_i
            a = self.omega * dt_i
            ca, sa = np.cos(a), np.sin(a)
            xs, ys = ca * xs - sa * ys, sa * xs + ca * ys

        _t_b = time.time()
        # ---------- ② 预测位姿（运动模型） ----------
        ob = None
        bx = by = bth = 0.0
        bx_now = by_now = bth_now = 0.0
        try:
            ob = self.tf_buffer.lookup_transform('odom', 'laser',
                                                 rclpy.time.Time.from_msg(msg.header.stamp))
            bx_now = ob.transform.translation.x
            by_now = ob.transform.translation.y
            qn = ob.transform.rotation
            bth_now = math.atan2(2 * (qn.w * qn.z + qn.x * qn.y), 1 - 2 * (qn.y * qn.y + qn.z * qn.z))
            bx = ob.transform.translation.x
            by = ob.transform.translation.y
            qb = ob.transform.rotation
            bth = math.atan2(2 * (qb.w * qb.z + qb.x * qb.y),
                             1 - 2 * (qb.y * qb.y + qb.z * qb.z))
        except Exception as e:
            # 扫描时刻查不到就回退到最新（保底）；此时位姿会滞后一个扫描周期
            try:
                ob = self.tf_buffer.lookup_transform('odom', 'laser', rclpy.time.Time(),
                                                     Duration(seconds=0.05))
                bx_now = ob.transform.translation.x
                by_now = ob.transform.translation.y
                qn = ob.transform.rotation
                bth_now = math.atan2(2 * (qn.w * qn.z + qn.x * qn.y),
                                     1 - 2 * (qn.y * qn.y + qn.z * qn.z))
                bx, by, bth = bx_now, by_now, bth_now
                self.get_logger().warn(
                    'odom→laser@scan 失败(%s)，回退最新 TF' % e, throttle_duration_sec=5.0)
            except Exception as e2:
                ob = None
                self.get_logger().warn('odom→laser TF 失败: %s' % e2, throttle_duration_sec=5.0)
        pred = None
        if self._mm is not None and ob is not None:
            px_, py_, pth_, pbx_, pby_, pbth_, pt_ = self._mm
            dtm = stamp - pt_
            if -1e-6 < dtm < 30.0:
                c = math.cos(-pbth_); s_ = math.sin(-pbth_)
                dxo = bx - pbx_; dyo = by - pby_
                rx = c * dxo - s_ * dyo
                ry = s_ * dxo + c * dyo
                dtho = bth - pbth_
                co, so = math.cos(pth_), math.sin(pth_)
                pred = np.array([px_ + co * rx - so * ry,
                                 py_ + so * rx + co * ry,
                                 pth_ + dtho])
        src = 'MM' if pred is not None else 'FALLBACK'
        if pred is None:
            # 没有历史
            if self.publish_map_to_odom:
                # 导航模式：用配置的初始 base 位姿换算到 laser 帧
                pred = np.array([self.initial_x, self.initial_y,
                                 self.initial_yaw + self.lidar_yaw])
            else:
                # 建图模式：用 AMCL/SLAM 的 map→laser 作为预测
                try:
                    tr = self.tf_buffer.lookup_transform('map', msg.header.frame_id,
                                                         rclpy.time.Time())
                except Exception:
                    self.n_notf += 1
                    self._publish_passthrough(msg)
                    return
                tx = tr.transform.translation.x
                ty = tr.transform.translation.y
                q = tr.transform.rotation
                th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                pred = np.array([tx, ty, th])
        self.get_logger().debug(
            'DBG src=%s pred=(%.2f,%.2f,%.1f°) ob=(%.2f,%.2f,%.1f°) dxo=%.2f mm=%s' % (
                src, pred[0], pred[1], math.degrees(pred[2]), bx, by, math.degrees(bth),
                (bx - self._mm[3]) if self._mm else 0.0,
                None if self._mm is None else (round(self._mm[0], 2), round(self._mm[1], 2),
                                               round(math.degrees(self._mm[2])), round(self._mm[6], 1))),
            throttle_duration_sec=1.0)

        _t_c = time.time()
        # 静止检测 + 空闲自动重定位（3588 算力足够：全局搜索约 0.3s）
        if ob is not None:
            if self._prev_ob is not None:
                mx = bx - self._prev_ob[0]; my = by - self._prev_ob[1]
                if (mx*mx + my*my) > (0.01*0.01) or abs(_norm(bth - self._prev_ob[2])) > 0.01:
                    self._idle_since = time.time()
            self._prev_ob = (bx, by, bth)
        if (self.auto_reloc_idle > 0.0 and self.publish_map_to_odom and not self._do_reloc
                and self.nav_state not in ('sending', 'prealign', 'running', 'aligning')
                and (time.time() - self._idle_since) > self.auto_reloc_idle
                and (time.time() - self._last_reloc_t) > self.auto_reloc_interval):
            self._do_reloc = True
            self._last_reloc_t = time.time()
        # ---------- ③ 相关扫描匹配 ----------
        pts = np.stack([xs, ys], axis=1)
        if len(pts) > self.maximum_points:
            step = max(1, len(pts) // self.maximum_points)
            pts_m = pts[::step]
        else:
            pts_m = pts
        matched = None
        score = 0.0
        vf = 0.0
        accepted = False
        dx = dy = dth = 0.0
        if self._do_reloc:
            self._do_reloc = False
            rp, rsc = self._global_reloc(pts_m, pred)
            if rp is not None:
                # 重新定位成功：直接落到匹配位姿
                self._mm = (rp[0], rp[1], rp[2], bx, by, bth, stamp)
                matched = rp
                score = rsc
                accepted = True
                dx = rp[0] - pred[0]
                dy = rp[1] - pred[1]
                dth = _norm(rp[2] - pred[2])
                pred = rp.copy()
        if not accepted:
            if self.use_match:
                matched, score, vf, accepted = self._match(pred, pts_m)
            else:
                matched = pred
                accepted = True

        if accepted and matched is not None:
            self.ok += 1
            out_x = pred[0] + self.correction_gain * (matched[0] - pred[0])
            out_y = pred[1] + self.correction_gain * (matched[1] - pred[1])
            out_th = pred[2] + self.correction_gain * _norm(matched[2] - pred[2])
            if not self._do_reloc:
                dx = matched[0] - pred[0]
                dy = matched[1] - pred[1]
                dth = _norm(matched[2] - pred[2])
        else:
            self.fail += 1
            out_x, out_y, out_th = pred[0], pred[1], pred[2]
            if self._do_reloc:
                pass

        # DBG3：拆分 out 位移来源
        try:
            if self._mm is not None:
                d_out = (out_x - self._mm[0], out_y - self._mm[1])
                d_odom = (bx_now - self._mm[3], by_now - self._mm[4])
                d_pred = (pred[0] - self._mm[0], pred[1] - self._mm[1])
                d_match = None if matched is None else (matched[0] - pred[0], matched[1] - pred[1])
                self.get_logger().debug(
                    'DBG3 d_out=(%.3f,%.3f) d_pred=(%.3f,%.3f) d_match=%s d_odom=(%.3f,%.3f) acc=%s score=%.2f vx=%.2f om=%.2f' % (
                        d_out[0], d_out[1], d_pred[0], d_pred[1],
                        'None' if d_match is None else '(%.3f,%.3f)' % d_match,
                        d_odom[0], d_odom[1], accepted, score, self.vx, self.omega),
                    throttle_duration_sec=1.0)
        except Exception as e:
            pass
        _t_d = time.time()
        # ---------- ④ 发布 /scan_pose（map 下的 laser 位姿） ----------
        ps_ = PoseStamped()
        ps_.header.stamp = msg.header.stamp
        ps_.header.frame_id = 'map'
        ps_.pose.position.x = out_x
        ps_.pose.position.y = out_y
        ps_.pose.orientation.z = math.sin(out_th / 2.0)
        ps_.pose.orientation.w = math.cos(out_th / 2.0)
        self.pub_pose.publish(ps_)

        if ob is not None:
            self._mm = (out_x, out_y, out_th, bx, by, bth, stamp)

        # ---------- ⑤a 导航模式：直接发布 map→odom（map→odom = out ∘ inv(当前 odom→laser)） ----------
        # TF 用当前时间戳发布：map→base(now) = out，与运动模型同基准，避免 TF 查询滞后导致放大
        if self.publish_map_to_odom and ob is not None:
            # 用当前 odom→laser 做基准（与运动模型同一份数据）。
            # 之前查 ob@scan 的 TF 一直失败（tf 缓冲滞后），导致 map→odom 基准错位、位姿被放大。
            bth = bth_now
            bx, by = bx_now, by_now
            # inv(odom→laser) 的平移
            ix_ = -math.cos(bth) * bx - math.sin(bth) * by
            iy_ = math.sin(bth) * bx - math.cos(bth) * by
            co_, so_ = math.cos(out_th), math.sin(out_th)
            mo_x = out_x + co_ * ix_ - so_ * iy_
            mo_y = out_y + so_ * ix_ + co_ * iy_
            mo_th = out_th - bth
            tmo = TransformStamped()
            tmo.header.stamp = self.get_clock().now().to_msg()
            tmo.header.frame_id = 'map'
            tmo.child_frame_id = 'odom'
            tmo.transform.translation.x = mo_x
            tmo.transform.translation.y = mo_y
            tmo.transform.rotation.z = math.sin(mo_th / 2.0)
            tmo.transform.rotation.w = math.cos(mo_th / 2.0)
            self.tf_broad.sendTransform(tmo)
            try:
                self.get_logger().debug(
                    'DBG2 out=(%.2f,%.2f,%.0f°) prev_out=(%.2f,%.2f,%.0f°) matched=%s pred=(%.2f,%.2f,%.0f°) ob_now=(%.2f,%.2f,%.0f°) '
                    'mo=(%.2f,%.2f,%.0f°) age_stamp=%.2fs' % (
                        out_x, out_y, math.degrees(out_th),
                        self._mm[0] if self._mm else 0.0, self._mm[1] if self._mm else 0.0,
                        math.degrees(self._mm[2]) if self._mm else 0.0,
                        'None' if matched is None else '(%.2f,%.2f,%.0f°)' % (matched[0], matched[1], math.degrees(matched[2])),
                        pred[0], pred[1], math.degrees(pred[2]),
                        bx_now, by_now, math.degrees(bth_now),
                        mo_x, mo_y, math.degrees(mo_th),
                        time.time() - stamp),
                    throttle_duration_sec=1.0)
            except Exception:
                pass

        # ---------- ⑤ 修正位姿 → TF odom→laser_aligned（建图模式） ----------
        if not self.publish_map_to_odom:
          try:
            to = self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            ox_, oy_ = to.transform.translation.x, to.transform.translation.y
            qo = to.transform.rotation
            oth = math.atan2(2 * (qo.w * qo.z + qo.x * qo.y),
                             1 - 2 * (qo.y * qo.y + qo.z * qo.z))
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

        # ---------- ⑥ 重新分箱发布 ----------
        ang_new = np.arctan2(ys, xs)
        rr_new = np.hypot(xs, ys)
        bins = 720
        out_bins = np.full(bins, np.inf, dtype=np.float32)
        bi = ((ang_new + math.pi) / (2 * math.pi) * bins).astype(np.int32) % bins
        np.minimum.at(out_bins, bi, rr_new.astype(np.float32))

        out = LaserScan()
        out.header = msg.header
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'laser' if self.publish_map_to_odom else self.align_frame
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
        self.pub_scan.publish(out)

        self._prof[0] += _t_b - _t_a
        self._prof[1] += _t_c - _t_b
        self._prof[2] += _t_d - _t_c
        self._prof[3] += time.time() - _t_d
        self._prof[4] += 1
        if (self.ok + self.fail) % 60 < 6:
            self.get_logger().info(
                '配准: 成功 %d 失败 %d, score=%.2f cov=%.2f, 修正 dx=%+.1fcm dy=%+.1fcm dθ=%+.2f°'
                % (self.ok, self.fail, score, vf, dx * 100, dy * 100, math.degrees(dth)),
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
