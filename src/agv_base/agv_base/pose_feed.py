"""把 scan_align 的相关扫描匹配位姿回灌给 AMCL（/initialpose），并做扫描延迟补偿。

match 给出的位姿是“扫描时刻”的，如果直接发给 AMCL，map→base 会比车实际位置
落后一个扫描周期（实测 ~0.1~0.2 m）。这里用 odom→base_link 的增量把位姿
推进到当前时刻，再用“当前时间戳”发给 AMCL，让 AMCL 的 map→odom 与当前
里程计对齐，位姿不滞后。
"""

import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import tf2_ros


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """2D 位姿复合 a ∘ b"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1],
            a[1] + s * b[0] + c * b[1],
            a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class PoseFeed(Node):

    def __init__(self):
        super().__init__('pose_feed')
        self.lidar_yaw = float(self.declare_parameter('lidar_yaw', -1.754).value)
        self.every = int(self.declare_parameter('every', 1).value)
        self.base_frame = str(self.declare_parameter('base_frame', 'base_link').value)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.create_subscription(PoseStamped, 'scan_pose', self.on_pose, 10)
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.cnt = 0

    def _odom_pose(self, stamp):
        """odom→base_link 的 2D 位姿（stamp=None 取最新）"""
        try:
            t = rclpy.time.Time() if stamp is None else stamp
            tr = self.tf_buffer.lookup_transform('odom', self.base_frame, t,
                                                 Duration(seconds=0.1))
        except Exception:
            return None
        q = tr.transform.rotation
        return (tr.transform.translation.x, tr.transform.translation.y, yaw_of(q))

    def on_pose(self, msg: PoseStamped):
        self.cnt += 1
        if self.every > 1 and (self.cnt % self.every) != 0:
            return
        th_l = yaw_of(msg.pose.orientation)
        th_b = th_l - self.lidar_yaw          # base = laser - (base→laser 的 yaw)
        base_scan = (msg.pose.position.x, msg.pose.position.y, th_b)

        # 扫描延迟补偿：把位姿从扫描时刻推进到当前时刻
        base_now = base_scan
        o_scan = self._odom_pose(msg.header.stamp)
        o_now = self._odom_pose(None)
        if o_scan is not None and o_now is not None:
            base_now = compose(base_scan, compose(inverse(o_scan), o_now))

        ip = PoseWithCovarianceStamped()
        ip.header.stamp = self.get_clock().now().to_msg()
        ip.header.frame_id = 'map'
        ip.pose.pose.position.x = base_now[0]
        ip.pose.pose.position.y = base_now[1]
        ip.pose.pose.orientation.z = math.sin(base_now[2] / 2.0)
        ip.pose.pose.orientation.w = math.cos(base_now[2] / 2.0)
        cov = [0.0] * 36
        cov[0] = 0.02
        cov[7] = 0.02
        cov[35] = 0.005
        ip.pose.covariance = cov
        self.pub.publish(ip)


def main(args=None):
    rclpy.init(args=args)
    node = PoseFeed()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
