#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool, String

from nav2_msgs.action import ComputePathToPose

import tf2_ros
from tf_transformations import euler_from_quaternion


def yaw_from_quat(q):
    _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
    return yaw


class CmdVelFSM(Node):
    def __init__(self):
        super().__init__('cmd_vel_fsm_node')

        # -------------------------
        # Parameters
        # -------------------------
        self.declare_parameter('goal_dist_th', 0.10)
        self.declare_parameter('stop_only_by_dist', True)
        self.declare_parameter('control_period_s', 0.05)

        self.declare_parameter('tf_map_frame', 'map')
        self.declare_parameter('tf_base_frame', 'base_link')

        self.declare_parameter('planner_action_name', 'compute_path_to_pose')
        self.declare_parameter('planner_id', 'GridBased')

        self.declare_parameter('fsm_state_topic', '/fsm_state')
        self.declare_parameter('console_log_period_s', 1.0)

        # ★ 画面表示用（制御には使わない）
        self.declare_parameter('lookahead_dist_m', 0.5)

        self.goal_dist_th = float(self.get_parameter('goal_dist_th').value)
        self.stop_only_by_dist = bool(self.get_parameter('stop_only_by_dist').value)
        self.control_period_s = float(self.get_parameter('control_period_s').value)

        self.map_frame = self.get_parameter('tf_map_frame').value
        self.base_frame = self.get_parameter('tf_base_frame').value

        self.planner_action_name = self.get_parameter('planner_action_name').value
        self.planner_id = self.get_parameter('planner_id').value

        self.fsm_state_topic = self.get_parameter('fsm_state_topic').value
        self.console_log_period_s = float(self.get_parameter('console_log_period_s').value)

        self.lookahead_dist_m = float(self.get_parameter('lookahead_dist_m').value)

        # -------------------------
        # State
        # -------------------------
        self.state = 'IDLE'
        self.prev_state = 'IDLE'   # ★追加
        self.goal_active = False
        self.goal_pose = None
        self.vanish_valid = False

        self.cmd_row = Twist()
        self.cmd_turn = Twist()

        self.latest_path = None
        self.frozen_path = None    # ★追加
        self.freeze_plan = False   # ★追加
        self.planner_busy = False

        self._last_console_log_time = None

        # -------------------------
        # TF
        # -------------------------
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # -------------------------
        # Planner client
        # -------------------------
        self.planner_client = ActionClient(
            self, ComputePathToPose, self.planner_action_name
        )

        # -------------------------
        # Subscribers
        # -------------------------
        self.create_subscription(PoseStamped, '/goal_pose', self.cb_goal, 10)
        self.create_subscription(Bool, '/cam/vanish_valid', self.cb_vanish, 10)
        self.create_subscription(Twist, '/cmd_vel/row_follow', self.cb_row, 10)
        self.create_subscription(Twist, '/cmd_vel/turn', self.cb_turn, 10)

        # -------------------------
        # Publishers
        # -------------------------
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_plan = self.create_publisher(Path, '/plan', 10)
        self.pub_state = self.create_publisher(String, self.fsm_state_topic, 10)

        self.timer = self.create_timer(self.control_period_s, self.update)

        self.get_logger().info('[FSM] Navigation FSM started')

    # -------------------------
    # Callbacks
    # -------------------------
    def cb_goal(self, msg):
        self.goal_pose = msg
        self.goal_active = True
        self.get_logger().info('[FSM] Goal received')

    def cb_vanish(self, msg):
        self.vanish_valid = bool(msg.data)

    def cb_row(self, msg):
        self.cmd_row = msg

    def cb_turn(self, msg):
        self.cmd_turn = msg

    # -------------------------
    # TF helper
    # -------------------------
    def get_current_pose_map(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
        except Exception:
            return None

        p = PoseStamped()
        p.header.frame_id = self.map_frame
        p.pose.position.x = tf.transform.translation.x
        p.pose.position.y = tf.transform.translation.y
        p.pose.orientation = tf.transform.rotation
        return p

    # -------------------------
    # Planner request
    # -------------------------
    def request_plan_if_needed(self, current_pose):
        if self.planner_busy or self.goal_pose is None or self.freeze_plan:  # ★修正
            return

        if not self.planner_client.wait_for_server(timeout_sec=0.0):
            return

        goal_msg = ComputePathToPose.Goal()
        goal_msg.start = current_pose
        goal_msg.goal = self.goal_pose
        goal_msg.planner_id = self.planner_id

        self.planner_busy = True
        send_future = self.planner_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._on_plan_goal_response)

    def _on_plan_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.planner_busy = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_plan_result)

    def _on_plan_result(self, future):

        if self.freeze_plan:   # ★追加：TURN中は無視
            self.planner_busy = False
            return

        self.latest_path = future.result().result.path
        self.pub_plan.publish(self.latest_path)
        self.planner_busy = False

    # -------------------------
    # Lookahead (for display only)
    # -------------------------
    def get_active_path(self):   # ★追加
        if self.freeze_plan and self.frozen_path is not None:
            return self.frozen_path
        return self.latest_path

    def compute_lookahead_point(self, current_pose):

        path = self.get_active_path()   # ★修正

        if path is None or len(path.poses) < 2:
            return None

        cx = current_pose.pose.position.x
        cy = current_pose.pose.position.y

        pts = [(ps.pose.position.x, ps.pose.position.y)
               for ps in path.poses]

        best_i = min(
            range(len(pts)),
            key=lambda i: (pts[i][0] - cx) ** 2 + (pts[i][1] - cy) ** 2
        )

        acc = 0.0
        for i in range(best_i, len(pts) - 1):
            x0, y0 = pts[i]
            x1, y1 = pts[i + 1]
            seg = math.hypot(x1 - x0, y1 - y0)
            if acc + seg >= self.lookahead_dist_m:
                t = (self.lookahead_dist_m - acc) / seg
                return (x0 + t * (x1 - x0), y0 + t * (y1 - y0))
            acc += seg

        return pts[-1]

    # -------------------------
    # Console log (FSM only)
    # -------------------------
    def console_log_1hz(self, state, dist, cmd, yaw, lookahead):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._last_console_log_time is None:
            self._last_console_log_time = now

        if now - self._last_console_log_time < self.console_log_period_s:
            return

        self._last_console_log_time = now

        la_str = '(nan, nan)' if lookahead is None \
            else f'({lookahead[0]:.2f}, {lookahead[1]:.2f})'

        self.get_logger().info(
            f'[FSM] state={state}  '
            f'cmd(v={cmd.linear.x:.3f}, w={cmd.angular.z:.3f})  '
            f'yaw={math.degrees(yaw):.1f}deg  '
            f'lookahead={la_str}  '
            f'dist={dist:.2f}m'
        )

    # -------------------------
    # Main loop
    # -------------------------
    def update(self):
        cmd = Twist()

        if not self.goal_active or self.goal_pose is None:
            self.state = 'IDLE'
            self.pub_cmd.publish(cmd)
            self.pub_state.publish(String(data=self.state))
            return

        current_pose = self.get_current_pose_map()
        if current_pose is None:
            return

        yaw_now = yaw_from_quat(current_pose.pose.orientation)

        dx = self.goal_pose.pose.position.x - current_pose.pose.position.x
        dy = self.goal_pose.pose.position.y - current_pose.pose.position.y
        dist = math.hypot(dx, dy)

        if dist < self.goal_dist_th:
            self.state = 'GOAL_STOP'
            self.goal_active = False
            self.pub_cmd.publish(Twist())
            self.pub_state.publish(String(data=self.state))
            self.get_logger().info('[FSM] Goal reached')
            return

        if self.latest_path is None or len(self.latest_path.poses) < 2:
            self.request_plan_if_needed(current_pose)

        # ---------- FSM ----------
        if self.vanish_valid:
            self.state = 'ROW_FOLLOW'
            cmd = self.cmd_row
        else:
            self.state = 'TURN'
            cmd = self.cmd_turn

        # ---------- ★ 状態遷移検出 ----------
        if self.prev_state != self.state:

            # ROW → TURN
            if self.prev_state == 'ROW_FOLLOW' and self.state == 'TURN':
                self.freeze_plan = True
                self.frozen_path = self.latest_path
                self.get_logger().info('[FSM] Path frozen (TURN start)')

            # TURN → ROW
            if self.prev_state == 'TURN' and self.state == 'ROW_FOLLOW':
                self.freeze_plan = False
                self.frozen_path = None
                self.get_logger().info('[FSM] Path unfrozen (ROW start)')

        self.prev_state = self.state
        # --------------------------------------

        self.pub_cmd.publish(cmd)
        self.pub_state.publish(String(data=self.state))

        lookahead = self.compute_lookahead_point(current_pose)
        self.console_log_1hz(self.state, dist, cmd, yaw_now, lookahead)


def main():
    rclpy.init()
    node = CmdVelFSM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

