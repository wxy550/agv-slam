"""慢速人工建图（由程序执行）

策略：
  ① 直行 → 前方 < 0.65 m
  ② 停车 1.5 秒（让激光匹配收敛）
  ③ 慢速转向 0.5 rad/s → 前方 > 1.2 m
  ④ 再停 1.5 秒
  ⑤ 循环，方向交替

硬安全（每 50 ms 检查）：
  · 车头 200° 内最近障碍 < 0.22 m → 立刻停车
  · < 0.30 m → 减速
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

V_CRUISE = 0.085
W_TURN = 0.5
STOP_NEAR = 0.65      # 前方小于此距离 → 停
GO_CLEAR = 1.20       # 转到此距离以上 → 前进
HARD_STOP = 0.22      # 硬停车
SLOW_ZONE = 0.40
PAUSE = 1.5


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
node = Node("mapdrive")
S = {"pts": None, "t": 0.0}


def on_scan(m):
    r = np.asarray(m.ranges, dtype=np.float64)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.03) & (r < 6.0)
    S["pts"] = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
    S["t"] = time.time()


sub = node.create_subscription(LaserScan, "/scan", on_scan, 5)


def front_min():
    p = S["pts"]
    if p is None or not len(p):
        return 9.9
    a = np.arctan2(p[:, 1], p[:, 0])
    sel = np.abs(a) < math.radians(100)
    return float(np.hypot(p[sel, 0], p[sel, 1]).min()) if sel.any() else 9.9


def all_min():
    p = S["pts"]
    return float(np.hypot(p[:, 0], p[:, 1]).min()) if p is not None and len(p) else 9.9


def side_min():
    """左/右侧 30~150° 的最小距离（原地转向时用，后方贴墙不算）。"""
    p = S["pts"]
    if p is None or not len(p):
        return 9.9
    a = np.abs(np.arctan2(p[:, 1], p[:, 0]))
    sel = (a > math.radians(30)) & (a < math.radians(150))
    return float(np.hypot(p[sel, 0], p[sel, 1]).min()) if sel.any() else 9.9


def motion_min():
    """前进方向 200° 内的最小距离（后方贴墙不算）。"""
    p = S["pts"]
    if p is None or not len(p):
        return 9.9
    a = np.arctan2(p[:, 1], p[:, 0])
    sel = np.abs(a) < math.radians(100)
    return float(np.hypot(p[sel, 0], p[sel, 1]).min()) if sel.any() else 9.9


def drive(v, w, dur):
    t = time.time()
    while time.time() - t < dur:
        rclpy.spin_once(node, timeout_sec=0.01)
        d = motion_min()
        if d < HARD_STOP:
            http("/twist?x=0&z=0")
            print("  ⛔ 硬停车 (%.2f m)" % d, flush=True)
            return False
        vv = v
        if d < SLOW_ZONE:
            vv = v * max(0.2, (d - HARD_STOP) / (SLOW_ZONE - HARD_STOP))
        http("/twist?x=%.3f&z=%.3f" % (vv, w))
        time.sleep(0.05)
    http("/twist?x=0&z=0")
    return True


def pause(sec):
    t0 = time.time()
    while time.time() - t0 < sec:
        rclpy.spin_once(node, timeout_sec=0.02)
        http("/twist?x=0&z=0")
        time.sleep(0.05)


t_start = time.time()
turn_dir = 1.0
cycle = 0
print("开始慢速建图（%.0f 秒）" % DUR, flush=True)
while time.time() - t_start < DUR:
    s = st()
    if s.get("volt", 9999) < 7.05:
        print("电压低 %.0f mV，结束" % s["volt"], flush=True)
        break
    cycle += 1
    # ① 直行
    t0 = time.time()
    while time.time() - t0 < 12 and front_min() > STOP_NEAR:
        rclpy.spin_once(node, timeout_sec=0.01)
        d = motion_min()
        if d < HARD_STOP:
            http("/twist?x=0&z=0")
            break
        vv = V_CRUISE
        if d < SLOW_ZONE:
            vv = V_CRUISE * max(0.2, (d - HARD_STOP) / (SLOW_ZONE - HARD_STOP))
        http("/twist?x=%.3f&z=0" % vv)
        time.sleep(0.05)
    http("/twist?x=0&z=0")
    print("第 %d 段: 直行结束，前方 %.2f m 最小 %.2f m" % (cycle, front_min(), all_min()), flush=True)
    # ② 停 1.5 秒（让匹配收敛）
    pause(PAUSE)
    # ③ 慢速转向
    t0 = time.time()
    turned = False
    while time.time() - t0 < 6.0 and front_min() < GO_CLEAR:
        rclpy.spin_once(node, timeout_sec=0.01)
        if side_min() < 0.15:
            http("/twist?x=0&z=0")
            break
        turned = True
        http("/twist?x=0&z=%.2f" % (W_TURN * turn_dir))
        time.sleep(0.05)
    http("/twist?x=0&z=0")
    if not turned:
        # 侧向太窄转不动 → 先后退再试
        print("        侧向过窄（%.2f m），后退脱困" % side_min(), flush=True)
        tb = time.time()
        while time.time() - tb < 2.0:
            rclpy.spin_once(node, timeout_sec=0.01)
            p = S["pts"]
            if p is not None and len(p):
                a = np.abs(np.arctan2(p[:, 1], p[:, 0]))
                sel = a > math.radians(140)
                rear = float(np.hypot(p[sel, 0], p[sel, 1]).min()) if sel.any() else 9.9
                if rear < 0.20:
                    break
            http("/twist?x=-0.06&z=0")
            time.sleep(0.05)
        http("/twist?x=0&z=0")
        pause(1.0)
    else:
        print("        转向结束，前方 %.2f m（用时 %.1f s）" % (front_min(), time.time() - t0), flush=True)
        pause(PAUSE)
    turn_dir = -turn_dir     # 方向交替，覆盖不同区域

http("/twist?x=0&z=0")
http("/cmd?c=stop")
print("建图结束，用时 %.0f 秒" % (time.time() - t_start), flush=True)
rclpy.shutdown()
