#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32


def yaw_from_quat(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class TurnControllerNode(Node):

    def __init__(self):
        super().__init__('turn_controller_node')

        # topics
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/um7/data')
        self.declare_parameter('cmd_out_topic', '/cmd_vel/turn')

        # speed
        self.declare_parameter('v_forward', 0.05)
        self.declare_parameter('v_min', 0.03)

        # angular limit
        self.declare_parameter('w_soft', 0.35)
        self.declare_parameter('w_max', 0.45)

        # control lookahead
        self.declare_parameter('lookahead_dist_m', 0.65)

        # reference point
        self.declare_parameter('ref_index_offset_points', 8)
        self.declare_parameter('ref_max_forward_points', 25)

        # timer
        self.declare_parameter('timer_hz', 10.0)

        # load
        self.plan_topic = self.get_parameter('plan_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.cmd_out_topic = self.get_parameter('cmd_out_topic').value

        self.timer_hz = float(self.get_parameter('timer_hz').value)

        # state
        self.path_xy = None
        self.odom_xy = None
        self.yaw_imu = None

        self.prev_time = None

        # sub
        self.create_subscription(Path, self.plan_topic, self.cb_plan, 10)
        self.create_subscription(Odometry, self.odom_topic, self.cb_odom, 10)
        self.create_subscription(Imu, self.imu_topic, self.cb_imu, 50)

        # pub
        self.pub_cmd = self.create_publisher(Twist, self.cmd_out_topic, 10)

        # debug pub
        self.pub_alpha = self.create_publisher(Float32, '/turn_debug/alpha', 10)
        self.pub_yr = self.create_publisher(Float32, '/turn_debug/yr', 10)

        period = 1.0 / max(1e-6, self.timer_hz)
        self.create_timer(period, self.on_timer)

        self.get_logger().info('[TURN-PP] started (debug alpha/yr enabled)')

    # ------------------------------------------------

    def cb_plan(self, msg):

        if not msg.poses:
            self.path_xy = None
            return

        self.path_xy = [
            (p.pose.position.x, p.pose.position.y)
            for p in msg.poses
        ]

    def cb_odom(self, msg):

        p = msg.pose.pose.position
        self.odom_xy = (p.x, p.y)

    def cb_imu(self, msg):

        q = msg.orientation
        self.yaw_imu = yaw_from_quat(q.x, q.y, q.z, q.w)

    # ------------------------------------------------

    def _to_robot(self, x, y, yaw, tx, ty):

        dx = tx - x
        dy = ty - y

        c = math.cos(yaw)
        s = math.sin(yaw)

        xr = c * dx + s * dy
        yr = -s * dx + c * dy

        return xr, yr

    # ------------------------------------------------

    def _nearest_index(self, x, y, yaw):

        best_i = 0
        best_d2 = 1e18

        for i, (px, py) in enumerate(self.path_xy):

            xr, _ = self._to_robot(x, y, yaw, px, py)

            if xr < 0.0:
                continue

            dx = px - x
            dy = py - y
            d2 = dx * dx + dy * dy

            if d2 < best_d2:
                best_d2 = d2
                best_i = i

        return best_i

    # ------------------------------------------------

    def _reference_point(self, ni, offset, cap):

        n = len(self.path_xy)

        offset = int(max(0, min(offset, cap)))

        ti = ni + offset

        if ti >= n:
            ti = n - 1

        return self.path_xy[ti]

    # ------------------------------------------------

    def _pure_w(self, alpha, v, Ld):

        return (2.0 * v * math.sin(alpha)) / max(1e-3, Ld)

    # ------------------------------------------------

    def on_timer(self):

        if self.path_xy is None:
            return
        if self.odom_xy is None:
            return
        if self.yaw_imu is None:
            return
        if len(self.path_xy) < 3:
            return

        # params
        v_f = float(self.get_parameter('v_forward').value)
        v_min = float(self.get_parameter('v_min').value)

        w_soft = float(self.get_parameter('w_soft').value)
        w_max = float(self.get_parameter('w_max').value)

        Ld = float(self.get_parameter('lookahead_dist_m').value)

        ref_N = int(self.get_parameter('ref_index_offset_points').value)
        ref_cap = int(self.get_parameter('ref_max_forward_points').value)

        # state
        x, y = self.odom_xy
        yaw = self.yaw_imu

        # nearest
        ni = self._nearest_index(x, y, yaw)

        tx, ty = self._reference_point(ni, ref_N, ref_cap)

        xr, yr = self._to_robot(x, y, yaw, tx, ty)

        if xr < 1e-6:
            return

        # alpha
        alpha = math.atan2(yr, xr)

        # first pass
        w1 = self._pure_w(alpha, v_f, Ld)
        w1 = max(-w_max, min(w_max, w1))

        # speed regulation
        if abs(w1) > w_soft:
            v = max(v_min, v_f * 0.7)
        else:
            v = v_f

        # second pass
        w = self._pure_w(alpha, v, Ld)
        w = max(-w_max, min(w_max, w))

        # publish cmd
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.pub_cmd.publish(msg)

        # publish debug
        ma = Float32()
        ma.data = float(alpha)

        my = Float32()
        my.data = float(yr)

        self.pub_alpha.publish(ma)
        self.pub_yr.publish(my)


def main(args=None):

    rclpy.init(args=args)

    node = TurnControllerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

