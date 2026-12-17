"""导航目标桥：把 topic 目标转成 Nav2 的 NavigateToPose action。

订阅:
    /nav_goal_request (geometry_msgs/PoseStamped, frame=map) → 发送导航目标
    /goal_cancel (std_msgs/Bool)                        → 取消当前目标
发布:
    /nav_status  (std_msgs/String)   JSON 文本：state / remaining / message
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String

from nav2_msgs.action import NavigateToPose


class NavGoal(Node):

    def __init__(self):
        super().__init__('nav_goal')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_handle = None
        self.state = 'idle'          # idle / sending / running / succeeded / failed / canceled
        self.remaining = None
        self.message = ''
        self._result_future = None

        self.create_subscription(PoseStamped, 'nav_goal_request', self.on_goal, 10)
        self.create_subscription(Bool, 'goal_cancel', self.on_cancel, 10)
        self.pub = self.create_publisher(String, 'nav_status', 10)
        self.create_timer(1.0, self.pub_status)
        self.get_logger().info('nav_goal 已启动（/nav_goal_request → navigate_to_pose）')

    # ---------- 目标 ----------
    def on_goal(self, msg: PoseStamped):
        if not self.client.wait_for_server(timeout_sec=0.5):
            self.state = 'failed'
            self.message = 'nav2 的 navigate_to_pose action 还没就绪'
            self.get_logger().warn(self.message)
            return
        goal = NavigateToPose.Goal()
        goal.pose = msg
        if not goal.pose.header.frame_id:
            goal.pose.header.frame_id = 'map'
        self.state = 'sending'
        self.remaining = None
        self.message = '已发送目标 (%.2f, %.2f)' % (
            msg.pose.position.x, msg.pose.position.y)
        self.get_logger().info(self.message)
        fut = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        fut.add_done_callback(self.on_goal_response)

    def on_goal_response(self, fut):
        try:
            gh = fut.result()
        except Exception as e:
            self.state = 'failed'
            self.message = '发送失败: %s' % e
            return
        if not gh.accepted:
            self.state = 'failed'
            self.message = '目标被拒绝（可能不在可达区域）'
            self.get_logger().warn(self.message)
            return
        self.goal_handle = gh
        self.state = 'running'
        self.message = '正在导航'
        self._result_future = gh.get_result_async()
        self._result_future.add_done_callback(self.on_result)

    def on_feedback(self, feedback_msg):
        try:
            fb = feedback_msg.feedback
            self.remaining = float(fb.distance_remaining)
        except Exception:
            pass

    def on_result(self, fut):
        try:
            res = fut.result()
            code = int(res.status)
        except Exception as e:
            self.state = 'failed'
            self.message = '结果异常: %s' % e
            return
        names = {4: 'succeeded', 5: 'canceled', 6: 'failed'}
        self.state = names.get(code, 'failed')
        self.message = {4: '到达目标', 5: '已取消', 6: '导航失败'}.get(code, 'state=%d' % code)
        self.goal_handle = None
        self.remaining = None
        self.get_logger().info('导航结束: %s' % self.message)

    # ---------- 取消 ----------
    def on_cancel(self, msg: Bool):
        if msg.data and self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.message = '正在取消'
            self.get_logger().info('收到取消请求')
        elif msg.data:
            self.message = '当前没有导航目标'

    # ---------- 状态 ----------
    def pub_status(self):
        st = {
            'state': self.state,
            'remaining': None if self.remaining is None else round(self.remaining, 2),
            'message': self.message,
            't': round(time.time(), 1),
        }
        self.pub.publish(String(data=json.dumps(st, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = NavGoal()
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
