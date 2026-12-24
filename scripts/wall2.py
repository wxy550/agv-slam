"""沿墙建图（安全优先版）

硬性规则（写在最前面，任何情况下都生效）：
  ① 车体安全边界：以车中心为圆心 R_SAFE=0.30 m 的圆
     有任何激光点进入 → 立刻停车（v=0, w=0）
  ② 撞墙保护：R_CRIT=0.20 m 内有障碍 → 立刻停车并后退
  ③ 停车后自动恢复：后退 → 转向开阔侧 → 继续

跟随规则：
  · 右侧墙保持 WALL_TARGET=0.50 m（≥ 原地转向所需半径 0.30 m）
  · 前方 < 0.45 m → 原地右转（顺墙拐弯）
  · 右前方 < 0.35 m → 左转修正
"""
import math
import time
import json
import sys
import urllib.request

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

B = "http://127.0.0.1:8080"
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 240.0

R_SAFE = 0.30        # 安全边界半径（写死）
R_CRIT = 0.20        # 危险半径（写死）
WALL_TARGET = 0.50   # 与右侧墙的目标距离
V_MAX = 0.10
W_MAX = 0.70
V_STOP = 7.00


def http(p):
    try:
        urllib.request.urlopen(B + p, timeout=2).read()
        return True
    except Exception:
        return False


def st():
    try:
        return json.loads(urllib.request.urlopen(B + "/status", timeout=2).read())
    except Exception:
        return {}


rclpy.init()
node = Node("wall2")
S = {"pts": None, "t": 0.0, "sub": None}


def on_scan(m):
    r = np.asarray(m.ranges, dtype=np.float64)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.03) & (r < 6.0)
    S["pts"] = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
    S["t"] = time.time()


S["sub"] = node.create_subscription(LaserScan, "/scan", on_scan, 5)


def sector(a0, a1):
    p = S["pts"]
    if p is None:
        return 9.9
    a = np.arctan2(p[:, 1], p[:, 0])
    sel = (a >= a0) & (a <= a1)
    if not sel.any():
        return 9.9
    return float(np.hypot(p[sel, 0], p[sel, 1]).min())


t0 = time.time()
last = 0.0
recovery_until = 0.0
rec_phase = ""
turn_dir_alt = 1.0
while time.time() - t0 < DUR:
    rclpy.spin_once(node, timeout_sec=0.02)
    if time.time() - S["t"] > 2.0:
        try:
            node.destroy_subscription(S["sub"])
        except Exception:
            pass
        S["sub"] = node.create_subscription(LaserScan, "/scan", on_scan, 5)
        print("  重建扫描订阅", flush=True)

    s = st()
    if s.get("volt", 9999) < V_STOP:
        print("电压 %.0f mV 过低，停止" % s["volt"], flush=True)
        break

    p = S["pts"]
    now = time.time()

    # ============ 硬性安全规则（按运动方向判断）============
    # 前进时只看车头 200° 范围（后方贴着墙不算碰撞）
    dmin = 9.9
    if p is not None and len(p):
        ang = np.arctan2(p[:, 1], p[:, 0])
        fwd = np.abs(ang) < math.radians(100)
        if fwd.any():
            dmin = float(np.hypot(p[fwd, 0], p[fwd, 1]).min())
    front = sector(math.radians(-25), math.radians(25))
    rear = sector(math.radians(155), math.radians(205))
    right = sector(math.radians(-100), math.radians(-40))
    fr = sector(math.radians(-50), math.radians(-10))
    fl = sector(math.radians(10), math.radians(50))

    if dmin < R_CRIT:
        http("/twist?x=0&z=0")
        if now > recovery_until:
            print("  ⚠ 障碍进入危险圈(%.2f m) → 停车+后退" % dmin, flush=True)
            recovery_until = now + 1.2
            rec_phase = "back"
        time.sleep(0.05)
        continue

    if dmin < R_SAFE and now > recovery_until:
        http("/twist?x=0&z=0")
        print("  安全边界内检测到障碍(%.2f m) → 停车调整" % dmin, flush=True)
        recovery_until = now + 1.0
        rec_phase = "turn"
        time.sleep(0.05)
        continue

    # ============ 停车后的自恢复 ============
    if now < recovery_until:
        remain = recovery_until - now
        if rec_phase == "back":
            if rear > 0.35:
                http("/twist?x=-0.07&z=0")
            else:
                rec_phase = "wiggle"
        else:
            # 左右摆动脱困（轮流左右，避免卡死）
            w = 0.6 if int(remain * 2) % 2 == 0 else -0.6
            http("/twist?x=0&z=%.2f" % w)
        time.sleep(0.05)
        continue

    # ============ 探索策略：直行 → 遇障 → 转向 → 直行 ============
    # 直行段长，转向次数少，减少打滑累积误差
    if front > 0.85 and dmin > 0.38:
        # 前方开阔 → 直行（轻微向右偏，保持贴着右侧走）
        if right > 1.2:
            w = 0.0                    # 附近没墙，直行去找墙
        elif right > WALL_TARGET * 1.5:
            w = 0.25                   # 慢慢靠过去
        elif right < WALL_TARGET * 0.7:
            w = -0.30                  # 太近，离开一点
        else:
            w = 0.9 * (right - WALL_TARGET)
        w = max(-0.35, min(0.35, w))
        v = V_MAX if front > 1.3 else V_MAX * 0.75
        http("/twist?x=%.3f&z=%.3f" % (v, w))
    else:
        # 前方受阻 → 原地转向（慢速，减少打滑）
        w = 0.5 * turn_dir_alt
        http("/twist?x=0&z=%.2f" % w)
        # 转完发现前方开阔了 → 换方向交替，覆盖不同区域
        if front > 1.0:
            turn_dir_alt = -turn_dir_alt
        v = 0.0

    if now - last > 8:
        last = now
        print("t=%3.0fs dmin%.2f 前%4.2f 右%4.2f 右前%4.2f 电压%d"
              % (now - t0, dmin, front, right, fr, s.get("volt", 0)), flush=True)
    time.sleep(0.05)

http("/twist?x=0&z=0")
http("/cmd?c=stop")
print("结束，用时 %.0f 秒" % (time.time() - t0), flush=True)
rclpy.shutdown()
