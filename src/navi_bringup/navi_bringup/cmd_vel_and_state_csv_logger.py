#!/usr/bin/env python3
import os
import csv
import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Float32


def yaw_from_quat(x, y, z, w):

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)

    return math.atan2(siny_cosp, cosy_cosp)


class CmdVelAndStateCSVLogger(Node):

    def __init__(self):
        super().__init__('cmd_vel_and_state_csv_logger')

        self.declare_parameter('save_dir', '~/log_csv')
        self.declare_parameter('timer_hz', 10.0)

        self.save_dir = os.path.expanduser(
            self.get_parameter('save_dir').value)

        os.makedirs(self.save_dir, exist_ok=True)

        self.timer_hz = float(self.get_parameter('timer_hz').value)

        # state
        self.latest_cmd = None
        self.latest_odom = None
        self.latest_state = None

        self.latest_alpha = None
        self.latest_yr = None

        # subs
        self.create_subscription(
            Twist, '/cmd_vel', self.cb_cmd, 10)

        self.create_subscription(
            Odometry, '/odom', self.cb_odom, 10)

        self.create_subscription(
            String, '/nav_state', self.cb_state, 10)

        self.create_subscription(
            Float32, '/turn_debug/alpha', self.cb_alpha, 10)

        self.create_subscription(
            Float32, '/turn_debug/yr', self.cb_yr, 10)

        # file
        ts = time.strftime('%Y%m%d_%H%M%S')

        self.csv_path = os.path.join(
            self.save_dir, f'nav_log_{ts}.csv')

        self.csv_file = open(self.csv_path, 'w', newline='')
        self.writer = csv.writer(self.csv_file)

        # header
        self.writer.writerow([
            'time',
            'x',
            'y',
            'yaw_deg',
            'v',
            'w',
            'state',
            'pp_alpha_deg',
            'pp_yr'
        ])

        self.csv_file.flush()

        # timer
        period = 1.0 / max(1e-6, self.timer_hz)
        self.create_timer(period, self.on_timer)

        self.get_logger().info(f'CSV logger started: {self.csv_path}')

    # --------------------------------------

    def cb_cmd(self, msg):

        self.latest_cmd = msg

    def cb_odom(self, msg):

        self.latest_odom = msg

    def cb_state(self, msg):

        self.latest_state = msg.data

    def cb_alpha(self, msg):

        self.latest_alpha = float(msg.data)

    def cb_yr(self, msg):

        self.latest_yr = float(msg.data)

    # --------------------------------------

    def on_timer(self):

        if self.latest_cmd is None:
            return
        if self.latest_odom is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        # odom
        p = self.latest_odom.pose.pose.position
        q = self.latest_odom.pose.pose.orientation

        x = p.x
        y = p.y
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w)

        # cmd
        v = self.latest_cmd.linear.x
        w = self.latest_cmd.angular.z

        # state
        state = self.latest_state if self.latest_state else 'NONE'

        # debug
        if self.latest_alpha is None:
            alpha_deg = float('nan')
        else:
            alpha_deg = math.degrees(self.latest_alpha)

        yr = self.latest_yr if self.latest_yr is not None else float('nan')

        # write
        self.writer.writerow([
            f'{now:.3f}',
            f'{x:.4f}',
            f'{y:.4f}',
            f'{math.degrees(yaw):.3f}',
            f'{v:.3f}',
            f'{w:.3f}',
            state,
            f'{alpha_deg:.3f}',
            f'{yr:.5f}'
        ])

        self.csv_file.flush()

    # --------------------------------------

    def destroy_node(self):

        try:
            self.csv_file.close()
        except Exception:
            pass

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = CmdVelAndStateCSVLogger()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

