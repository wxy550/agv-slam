"""自动探索建图：前进 → 遇障转向 → 继续，边走边建图。"""
import math
import threading
import time
import json
import urllib.request

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

B = "http://127.0.0.1:8080"
DURATION = float(__import__('sys').argv[1]) if len(__import__('sys').argv) > 1 else 300.0
V_MIN_PAUSE = 7.05          # 电压低于此值停止
FRONT_STOP = 0.55           # 前方小于此距离就转向
FRONT_GO = 0.75             # 前方大于此距离才前进

def http(path, timeout=2):
    try:
        urllib.request.urlopen(B + path, timeout=timeout).read()
        return True
    except Exception:
        return False

def status():
    try:
        return json.loads(urllib.request.urlopen(B + "/status", timeout=2).read())
    except Exception:
        return {}

rclpy.init()
node = Node("explorer")
state = {"scan": None, "odom": None}

node.create_subscription(LaserScan, "/scan", lambda m: state.__setitem__("scan", m), 5)
node.create_subscription(Odometry, "/odom", lambda m: state.__setitem__("odom", m), 20)

# 提高档位
for _ in range(20): http("/cmd?c=down")
for _ in range(13): http("/cmd?c=up")
time.sleep(0.5)
print("档位:", status().get("speed"), flush=True)

def sector(amin, amax):
    m = state["scan"]
    if m is None:
        return 9.9
    r = np.asarray(m.ranges, dtype=np.float64)
    ang = m.angle_min + np.arange(len(r)) * m.angle_increment
    sel = (ang >= amin) & (ang <= amax) & np.isfinite(r) & (r > 0.05)
    return float(r[sel].min()) if sel.any() else 9.9

t0 = time.time()
mode = "fwd"
mode_t = 0.0
turn_dir = 1
last_log = 0
max_range = 0.0
while time.time() - t0 < DURATION:
    rclpy.spin_once(node, timeout_sec=0.02)
    st = status()
    if st.get("volt", 9999) and st["volt"] < V_MIN_PAUSE:
        print("电压过低 %.0f mV，停止" % st["volt"], flush=True)
        break
    front = sector(math.radians(-30), math.radians(30))
    left = sector(math.radians(30), math.radians(100))
    right = sector(math.radians(-100), math.radians(-30))
    now = time.time()

    if mode == "fwd":
        if front < FRONT_STOP:
            mode = "turn"
            mode_t = now
            turn_dir = 1 if left > right else -1
            http("/cmd?c=stop")
            print("  前方 %.2f m → 转向 %s" % (front, "左" if turn_dir > 0 else "右"), flush=True)
        elif front > FRONT_STOP:
            http("/drive?v=1&h=0")
    else:  # turn
        if front > FRONT_GO:
            mode = "fwd"
            http("/cmd?c=stop")
            print("  空间够（前方 %.2f m）→ 前进" % front, flush=True)
        elif now - mode_t > 10.0:
            # 转太久还是不通 → 换个方向，绝不硬往前冲
            turn_dir = -turn_dir
            mode_t = now
            print("  转 10 秒仍受阻 → 换方向", flush=True)
        else:
            http("/cmd?c=spinleft" if turn_dir > 0 else "/cmd?c=spinright")

    if now - last_log > 10:
        last_log = now
        o = state["odom"]
        pos = ""
        if o is not None:
            pos = "(%.1f, %.1f)" % (o.pose.pose.position.x, o.pose.pose.position.y)
        print("t=%3.0fs %-4s 前方%4.2f 左%4.2f 右%4.2f 位置%s 电压%d" %
              (now - t0, mode, front, left, right, pos, st.get("volt", 0)), flush=True)
    time.sleep(0.15)

http("/cmd?c=stop")
print("探索结束，用时 %.0f 秒" % (time.time() - t0), flush=True)
rclpy.shutdown()
