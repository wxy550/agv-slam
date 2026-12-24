import sys, time, math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
rclpy.init(); n=Node("sc")
got={}
n.create_subscription(LaserScan,"/scan",lambda m: got.setdefault("m",m),5)
t=time.time()
while time.time()-t<5 and "m" not in got: rclpy.spin_once(n, timeout_sec=0.1)
if "m" not in got:
    print("无扫描数据"); sys.exit(1)
m=got["m"]; r=np.asarray(m.ranges,dtype=float)
ang=m.angle_min+np.arange(len(r))*m.angle_increment
out=[]
for name,c in (("前",0),("右前",45),("右",90),("右后",135),("后",180),("左后",225),("左",270),("左前",315)):
    d=np.abs(((np.degrees(ang)-c+180)%360)-180)
    sel=(d<25)&np.isfinite(r)&(r>0.05)
    v=r[sel].min() if sel.any() else float('inf')
    out.append("%s %.2f" % (name, v))
print("  " + " | ".join(out))
rclpy.shutdown()
