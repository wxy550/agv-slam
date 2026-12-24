"""导航目标桥：把 topic 目标转成 Nav2 的 NavigateToPose action，并在到达后精确对准目标朝向。

订阅:
    /nav_goal_request (geometry_msgs/PoseStamped, frame=map) → 发送导航目标
    /goal_cancel (std_msgs/Bool)                        → 取消当前目标
    /rotate_status (std_msgs/String)                    → chassis 的原地转状态
发布:
    /nav_status  (std_msgs/String)   JSON 文本：state / remaining / message
    /cmd_rotate_deg (std_msgs/Float32) → 到达后精确对准目标朝向（chassis 的 IMU 闭环转角）

流程：Nav2 把车送到目标点（nav2_params 的 yaw_goal_tolerance 调大，导航不管最终朝向）→
      nav_goal 用 TF map→base 算出与目标 yaw 的差 → 发 /cmd_rotate_deg → 等转角完成 → succeeded。
参数:
    align_enable (True)      是否启用到达后对准朝向
    align_tol_deg (2.0)      对准完成阈值（度）
    align_settle_s (0.6)     导航结束后先等车停稳再量朝向（秒）
    align_timeout_s (30.0)   对准超时（秒）
    align_retries (0)        转完再复核的次数（默认 0：一次转完就算；避免追着定位漂移跑）
"""

import json
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Float32, String
import tf2_ros

from nav2_msgs.action import NavigateToPose, ComputePathToPose


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class NavGoal(Node):

    def __init__(self):
        super().__init__('nav_goal')

        d = self.declare_parameter
        self.align_enable = bool(d('align_enable', True).value)
        self.align_tol = math.radians(float(d('align_tol_deg', 2.0).value))
        self.align_settle = float(d('align_settle_s', 0.6).value)
        self.align_timeout = float(d('align_timeout_s', 30.0).value)
        self.align_retries = int(d('align_retries', 0).value)
        self.prealign_enable = bool(d('prealign_enable', True).value)
        self.prealign_threshold = math.radians(float(d('prealign_threshold_deg', 90.0).value))
        self.prealign_timeout = float(d('prealign_timeout_s', 20.0).value)
        self.prealign_margin = math.radians(float(d('prealign_margin_deg', 20.0).value))

        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.plan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.goal_handle = None
        self.state = 'idle'          # idle / sending / running / aligning / succeeded / failed / canceled
        self.remaining = None
        self.message = ''
        self._result_future = None
        self.goal_yaw = None
        self.rot_status = None
        self._aligning = False
        self._align_phase = 'idle'   # idle / settle / rotating
        self._align_t0 = 0.0
        self._align_attempts = 0
        self._align_rot_seen = False
        self._pre_msg = None
        self._pre_active = False
        self._pre_seen = False
        self._pre_t0 = 0.0
        self._plan_msg = None

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(PoseStamped, 'nav_goal_request', self.on_goal, 10)
        self.create_subscription(Bool, 'goal_cancel', self.on_cancel, 10)
        self.create_subscription(String, 'rotate_status', self.on_rot_status, 10)
        self.pub = self.create_publisher(String, 'nav_status', 10)
        self.rot_pub = self.create_publisher(Float32, 'cmd_rotate_deg', 5)
        self.create_timer(1.0, self.pub_status)
        self.create_timer(0.1, self.tick_align)
        self.get_logger().info(
            'nav_goal 已启动（/nav_goal_request → navigate_to_pose；到达后精确对准目标朝向 align=%s）'
            % self.align_enable)

    # ---------- 目标 ----------
    def on_goal(self, msg: PoseStamped):
        # 新目标：中止还在进行的"对准朝向"/"原地转向"
        self._aligning = False
        self._pre_active = False
        self._align_phase = 'idle'
        try:
            self.rot_pub.publish(Float32(data=0.0))
        except Exception:
            pass

        q = msg.pose.orientation
        self.goal_yaw = 2.0 * math.atan2(q.z, q.w)

        # 先规划路线，再按路线起点方向原地对准，然后导航
        if self.prealign_enable:
            self._plan_for_prealign(msg)
            return
        self._send_goal(msg)

    def _plan_for_prealign(self, msg):
        if not self.plan_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn('planner 未就绪，跳过预对准')
            self._send_goal(msg)
            return
        g = ComputePathToPose.Goal()
        g.goal = msg
        if not g.goal.header.frame_id:
            g.goal.header.frame_id = 'map'
        g.planner_id = 'GridBased'
        g.use_start = False
        g.start = msg
        self._plan_msg = msg
        self.state = 'planning'
        self.message = '正在规划路线'
        fut = self.plan_client.send_goal_async(g)
        fut.add_done_callback(self._on_plan_response)

    def _on_plan_response(self, fut):
        try:
            gh = fut.result()
        except Exception:
            gh = None
        if gh is None or not gh.accepted:
            self.get_logger().warn('规划请求被拒绝，直接导航')
            self._send_goal(self._plan_msg)
            return
        rf = gh.get_result_async()
        rf.add_done_callback(self._on_plan_result)

    def _on_plan_result(self, fut):
        msg = self._plan_msg
        try:
            path = fut.result().result.path.poses
        except Exception:
            path = []
        if len(path) < 2:
            self.get_logger().warn('规划失败/空路径，直接导航')
            self._send_goal(msg)
            return
        pose = self._cur_pose()
        if pose is None:
            self._send_goal(msg)
            return
        x, y, yaw = pose
        acc = 0.0
        px, py = path[0].pose.position.x, path[0].pose.position.y
        ref = path[0].pose.position
        for i in range(1, len(path)):
            q = path[i].pose.position
            acc += math.hypot(q.x - px, q.y - py)
            px, py = q.x, q.y
            if acc >= 0.35:
                ref = q
                break
        diff = _wrap(math.atan2(ref.y - y, ref.x - x) - yaw)
        if abs(diff) > self.prealign_threshold:
            # 预留 margin 的夹角：原地转 diff 少转一点，剩下的在前进中用转向修正
            turn = diff - math.copysign(self.prealign_margin, diff)
            self._pre_msg = msg
            self._pre_active = True
            self._pre_t0 = time.time()
            self._pre_seen = False
            self.state = 'prealign'
            self.remaining = None
            self.message = '按路线方向原地转 %.1f°（预留 %.0f° 行进中修正）' % (
                math.degrees(turn), math.degrees(self.prealign_margin))
            self.get_logger().info(self.message)
            self.rot_pub.publish(Float32(data=math.degrees(turn)))
            return
        self._send_goal(msg)

    def _send_goal(self, msg):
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
        self.goal_handle = None
        self.remaining = None
        if code == 4:
            if self.align_enable and self.goal_yaw is not None:
                self.state = 'aligning'
                self.message = '到达位置，对准目标朝向'
                self._aligning = True
                self._align_phase = 'settle'
                self._align_t0 = time.time()
                self._align_attempts = 0
                self._align_rot_seen = False
                self.get_logger().info('导航到达位置，开始对准目标朝向')
                return
            self.state = 'succeeded'
            self.message = '到达目标'
            self.get_logger().info('导航结束: %s' % self.message)
            return
        self.state = names.get(code, 'failed')
        self.message = {5: '已取消', 6: '导航失败'}.get(code, 'state=%d' % code)
        self.get_logger().info('导航结束: %s' % self.message)

    # ---------- 到达后的精确对准朝向 ----------
    def _cur_pose(self):
        try:
            tr = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            t = tr.transform.translation
            q = tr.transform.rotation
            return (t.x, t.y, 2.0 * math.atan2(q.z, q.w))
        except Exception:
            return None

    def _cur_yaw(self):
        try:
            tr = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            q = tr.transform.rotation
            return 2.0 * math.atan2(q.z, q.w)
        except Exception:
            return None

    def on_rot_status(self, msg: String):
        self.rot_status = msg.data

    def _finish_align(self, ok, msg):
        self._aligning = False
        self._align_phase = 'idle'
        self.state = 'succeeded' if ok else 'failed'
        self.message = msg
        self.get_logger().info('对准朝向结束: %s' % msg)

    def tick_align(self):
        if self._pre_active:
            now = time.time()
            if (now - self._pre_t0) > self.prealign_timeout:
                self.rot_pub.publish(Float32(data=0.0))
                self._pre_active = False
                self.state = 'failed'
                self.message = '原地转向超时'
                return
            st = None
            if self.rot_status:
                try:
                    st = json.loads(self.rot_status)
                except Exception:
                    st = None
            if st is None:
                return
            if st.get('active'):
                self._pre_seen = True
                self.message = '先原地转 %.1f°（已转 %.1f°）' % (
                    float(st.get('target_deg', 0.0)), float(st.get('moved_deg', 0.0)))
            elif self._pre_seen:
                self._pre_active = False
                reason = st.get('reason', '')
                if reason == 'done':
                    self.get_logger().info('原地转向完成，开始导航')
                    self._send_goal(self._pre_msg)
                else:
                    self.state = 'failed'
                    self.message = '原地转向失败（%s）' % reason
            return
        if not self._aligning:
            return
        now = time.time()
        if (now - self._align_t0) > self.align_timeout:
            self.rot_pub.publish(Float32(data=0.0))
            self._finish_align(False, '对准朝向超时')
            return

        if self._align_phase == 'settle':
            if (now - self._align_t0) < self.align_settle:
                return
            yaw = self._cur_yaw()
            if yaw is None:
                return
            err = _wrap(self.goal_yaw - yaw)
            if abs(err) <= self.align_tol:
                self._finish_align(True, '到达目标（朝向已对准）')
                return
            deg = math.degrees(err)
            self.get_logger().info('对准目标朝向：差 %.1f°，发原地转' % deg)
            self.rot_pub.publish(Float32(data=deg))
            self._align_phase = 'rotating'
            self._align_t0 = now
            self._align_rot_seen = False
            self.message = '对准朝向：转 %.1f°' % deg
            return

        if self._align_phase == 'rotating':
            st = None
            if self.rot_status:
                try:
                    st = json.loads(self.rot_status)
                except Exception:
                    st = None
            if st is None:
                return
            if st.get('active'):
                self._align_rot_seen = True
                self.message = '对准朝向：转 %.1f°（已转 %.1f°）' % (
                    float(st.get('target_deg', 0.0)), float(st.get('moved_deg', 0.0)))
            elif self._align_rot_seen:
                self._align_rot_seen = False
                reason = st.get('reason', '')
                if reason == 'done':
                    self._align_attempts += 1
                    if self._align_attempts > self.align_retries:
                        self._finish_align(True, '到达目标（朝向已对准）')
                    else:
                        self._align_phase = 'settle'
                        self._align_t0 = now
                else:
                    self._finish_align(False, '对准朝向失败（%s）' % reason)
            return

    # ---------- 取消 ----------
    def on_cancel(self, msg: Bool):
        if msg.data:
            if self._aligning:
                self.rot_pub.publish(Float32(data=0.0))
                self._finish_align(False, '已取消')
                return
            if self._pre_active:
                self.rot_pub.publish(Float32(data=0.0))
                self._pre_active = False
                self.state = 'canceled'
                self.message = '已取消'
                return
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
                self.message = '正在取消'
                self.get_logger().info('收到取消请求')
            else:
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
