#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32


# -----------------------------
# Utility
# -----------------------------
def yaw_from_quat(x, y, z, w):

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)

    return math.atan2(siny_cosp, cosy_cosp)


# =============================
# Pure Pursuit Turn Controller
# =============================
class TurnPPController(Node):

    def __init__(self):
        super().__init__('turn_controller_pp_node2')

        # -------------------------
        # Topics
        # -------------------------
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/um7/data')
        self.declare_parameter('cmd_out_topic', '/cmd_vel/turn')

        # -------------------------
        # Speed
        # -------------------------
        self.declare_parameter('v_forward', 0.07)
        self.declare_parameter('v_min', 0.03)

        # -------------------------
        # Angular limit
        # -------------------------
        self.declare_parameter('w_soft', 0.35)
        self.declare_parameter('w_max', 0.45)

        # -------------------------
        # Lookahead
        # -------------------------
        self.declare_parameter('lookahead_dist_m', 0.4)

        # -------------------------
        # Timer
        # -------------------------
        self.declare_parameter('timer_hz', 10.0)

        # -------------------------
        # Load params
        # -------------------------
        self.plan_topic = self.get_parameter('plan_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.cmd_out_topic = self.get_parameter('cmd_out_topic').value

        self.timer_hz = float(self.get_parameter('timer_hz').value)

        # -------------------------
        # State
        # -------------------------
        self.path_xy = None
        self.odom_xy = None
        self.yaw = None

        # -------------------------
        # Subscribers
        # -------------------------
        self.create_subscription(Path, self.plan_topic, self.cb_plan, 10)
        self.create_subscription(Odometry, self.odom_topic, self.cb_odom, 10)
        self.create_subscription(Imu, self.imu_topic, self.cb_imu, 50)

        # -------------------------
        # Publisher
        # -------------------------
        self.pub_cmd = self.create_publisher(Twist, self.cmd_out_topic, 10)

        # Debug
        self.pub_alpha = self.create_publisher(Float32, '/turn_debug/alpha', 10)
        self.pub_yr = self.create_publisher(Float32, '/turn_debug/yr', 10)

        # -------------------------
        # Timer
        # -------------------------
        period = 1.0 / max(1e-6, self.timer_hz)
        self.create_timer(period, self.on_timer)

        self.get_logger().info('[TURN-PP2] Nearest + Lookahead PP started')

    # =================================================
    # Callbacks
    # =================================================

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
        self.yaw = yaw_from_quat(q.x, q.y, q.z, q.w)

    # =================================================
    # Geometry
    # =================================================

    def to_robot_frame(self, x, y, yaw, tx, ty):

        dx = tx - x
        dy = ty - y

        c = math.cos(yaw)
        s = math.sin(yaw)

        xr = c * dx + s * dy
        yr = -s * dx + c * dy

        return xr, yr

    # =================================================
    # Nearest point search
    # =================================================

    def search_nearest_index(self, x, y):

        best_i = 0
        best_d2 = 1e18

        for i, (px, py) in enumerate(self.path_xy):

            dx = px - x
            dy = py - y

            d2 = dx * dx + dy * dy

            if d2 < best_d2:
                best_d2 = d2
                best_i = i

        return best_i

    # =================================================
    # Lookahead from nearest
    # =================================================

    def search_lookahead_from_nearest(self, x, y, Ld):

        ni = self.search_nearest_index(x, y)

        acc = 0.0

        for i in range(ni, len(self.path_xy) - 1):

            x0, y0 = self.path_xy[i]
            x1, y1 = self.path_xy[i + 1]

            seg = math.hypot(x1 - x0, y1 - y0)

            if acc + seg >= Ld:

                t = (Ld - acc) / seg

                tx = x0 + t * (x1 - x0)
                ty = y0 + t * (y1 - y0)

                return tx, ty

            acc += seg

        return self.path_xy[-1]

    # =================================================
    # Pure Pursuit formula
    # =================================================

    def pure_w(self, alpha, v, Ld):

        return (2.0 * v * math.sin(alpha)) / max(1e-3, Ld)

    # =================================================
    # Main loop
    # =================================================

    def on_timer(self):

        if self.path_xy is None:
            return

        if self.odom_xy is None:
            return

        if self.yaw is None:
            return

        if len(self.path_xy) < 3:
            return

        # -------------------------
        # Params
        # -------------------------
        v_f = float(self.get_parameter('v_forward').value)
        v_min = float(self.get_parameter('v_min').value)

        w_soft = float(self.get_parameter('w_soft').value)
        w_max = float(self.get_parameter('w_max').value)

        Ld = float(self.get_parameter('lookahead_dist_m').value)

        # -------------------------
        # State
        # -------------------------
        x, y = self.odom_xy
        yaw = self.yaw

        # -------------------------
        # Lookahead (nearest based)
        # -------------------------
        tx, ty = self.search_lookahead_from_nearest(x, y, Ld)

        xr, yr = self.to_robot_frame(x, y, yaw, tx, ty)

        if xr < 1e-6:
            return

        # -------------------------
        # Alpha
        # -------------------------
        alpha = math.atan2(yr, xr)

        # -------------------------
        # First PP
        # -------------------------
        w1 = self.pure_w(alpha, v_f, Ld)
        w1 = max(-w_max, min(w_max, w1))

        # -------------------------
        # Speed control
        # -------------------------
        if abs(w1) > w_soft:
            v = max(v_min, v_f * 0.7)
        else:
            v = v_f

        # -------------------------
        # Second PP
        # -------------------------
        w = self.pure_w(alpha, v, Ld)
        w = max(-w_max, min(w_max, w))

        # -------------------------
        # Publish
        # -------------------------
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)

        self.pub_cmd.publish(cmd)

        # -------------------------
        # Debug
        # -------------------------
        ma = Float32()
        ma.data = float(alpha)

        my = Float32()
        my.data = float(yr)

        self.pub_alpha.publish(ma)
        self.pub_yr.publish(my)


# =================================================
# Main
# =================================================
def main(args=None):

    rclpy.init(args=args)

    node = TurnPPController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

