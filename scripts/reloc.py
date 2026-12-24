"""用当前扫描和静态地图全局匹配，估计机器人在 map 中的位姿。"""
import sys, math, time
sys.path.insert(0, '/home/ztl/agv_ws/src/agv_base')
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from agv_base.nav_node import load_map, inflate

MAP = '/home/ztl/maps/robot_area.yaml'
grid, res, org = load_map(MAP)
safe = inflate(grid, 0.22 / res) | (grid == -1)
oys, oxs = np.where(grid == 100)
map_pts = np.stack([oxs * res + org[0] + res / 2, oys * res + org[1] + res / 2], axis=1)
if len(map_pts) > 1500:
    map_pts = map_pts[np.linspace(0, len(map_pts) - 1, 1500).astype(int)]

rclpy.init()
n = Node('reloc')
scan = {}
n.create_subscription(LaserScan, '/scan', lambda m: scan.setdefault('m', m), 5)
t = time.time()
while time.time() - t < 6 and 'm' not in scan:
    rclpy.spin_once(n, timeout_sec=0.1)
if 'm' not in scan:
    print("没收到 /scan"); sys.exit(1)
m = scan['m']
r = np.asarray(m.ranges, dtype=np.float64)
ang = m.angle_min + np.arange(len(r)) * m.angle_increment
ok = np.isfinite(r) & (r > 0.12) & (r < 8.0)
pts = np.stack([r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], axis=1)
pts = pts[np.linspace(0, len(pts) - 1, 40).astype(int)]
print("扫描点 %d 个" % len(pts))

# 粗搜索：空闲格每 0.3m × 24 朝向
free = (grid == 0) & (~safe)
cys, cxs = np.where(free)
cand = list(zip(cxs, cys))
step = max(1, int(0.30 / res))
cand = cand[::step]
if len(cand) > 400:
    cand = cand[::max(1, len(cand) // 400)]
best = None
for gx, gy in cand:
    cx = gx * res + org[0] + res / 2
    cy = gy * res + org[1] + res / 2
    for k in range(24):
        th = k * math.pi / 12
        c, s = math.cos(th), math.sin(th)
        W = pts @ np.array([[c, s], [-s, c]]).T + np.array([cx, cy])
        d2 = ((W[:, None, :] - map_pts[None, :, :]) ** 2).sum(axis=2).min(axis=1)
        sc = float(np.sqrt(d2.mean()))
        if best is None or sc < best[0]:
            best = (sc, cx, cy, th)
err, x, y, th = best
print("粗匹配: (%.2f, %.2f, %.0f°) 误差 %.2f m" % (x, y, math.degrees(th), err))

# 精修
for _ in range(25):
    c, s = math.cos(th), math.sin(th)
    W = pts @ np.array([[c, -s], [s, c]]).T + np.array([x, y])
    d2 = ((W[:, None, :] - map_pts[None, :, :]) ** 2).sum(axis=2)
    j = d2.argmin(axis=1)
    err = math.sqrt(d2[np.arange(len(W)), j].mean())
    T = map_pts[j]
    Wc, Tc = W.mean(axis=0), T.mean(axis=0)
    H = (W - Wc).T @ (T - Tc)
    U, _, Vt = np.linalg.svd(H)
    Rd = Vt.T @ U.T
    if np.linalg.det(Rd) < 0:
        Vt[1, :] *= -1; Rd = Vt.T @ U.T
    td = Tc - Rd @ Wc
    dth = math.atan2(Rd[1, 0], Rd[0, 0])
    x += td[0]; y += td[1]; th += dth
    if abs(dth) < 1e-4 and np.hypot(*td) < 1e-4: break
print("精修后: (%.2f, %.2f, %.0f°) 误差 %.3f m" % (x, y, math.degrees(th), err))
if err > best[0]:
    err, x, y, th = best
    print("精修发散，采用粗匹配结果")
print("SEND %.3f %.3f %.4f" % (x, y, th))
rclpy.shutdown()
