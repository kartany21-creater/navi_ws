#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Bool as BoolMsg


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def angdiff(a: float, b: float) -> float:
    return wrap_pi(a - b)


class RowFollowController(Node):

    def __init__(self):
        super().__init__('row_follow_controller')

        # ================= Parameters =================

        self.declare_parameter('v_forward', 0.1)
        self.declare_parameter('v_min', 0.06)
        self.declare_parameter('force_constant_speed', True)

        self.declare_parameter('control_rate_hz', 10.0)

        self.start_time = time.time()
        self.startup_wait_s = 8.0

        # PID gains
        self.declare_parameter('Kp_dx', 0.1)
        self.declare_parameter('K_theta', 0.5)
        self.declare_parameter('Kd_dx', 0.1)

        # Angular limits
        self.declare_parameter('w_soft', 0.4)
        self.declare_parameter('w_max', 0.6)

        # EMA
        self.declare_parameter('ema_tau_s', 0.5)

        # Stale control
        self.declare_parameter('staleness_timeout_s', 1.0)
        self.declare_parameter('startup_grace_s', 1.5)
        self.declare_parameter('safety_stop_on_stale', False)

        # ===== 追加（camθジャンプガード）=====
        self.declare_parameter('cam_jump_deg', 7.0)
        self.declare_parameter('cam_off_frames', 3)

        self.cam_jump_th = math.radians(
            float(self.get_parameter('cam_jump_deg').value)
        )

        self.cam_off_frames = int(
            self.get_parameter('cam_off_frames').value
        )

        # ================= Sub / Pub =================

        self.sub_dx = self.create_subscription(
            Float32, '/cam_dx', self.on_dx, 10)

        self.sub_theta = self.create_subscription(
            Float32, '/cam_theta', self.on_theta, 10)

        self.sub_valid = self.create_subscription(
            BoolMsg, '/cam/vanish_valid', self.on_valid, 10)

        self.pub_cmd = self.create_publisher(
            Twist, '/cmd_vel/row_follow', 10)

        # ================= State =================

        self.last_dx = None
        self.last_theta = None
        self.last_valid = False

        self.last_msg_time = None

        # EMA
        self.dx_ema = None
        self.theta_ema = None
        self.prev_dx_ema = None

        # ===== 追加 State（ジャンプガード用）=====
        self.prev_theta = None
        self.off_cnt = 0

        # Timer
        hz = float(self.get_parameter('control_rate_hz').value)

        self.timer = self.create_timer(
            1.0 / max(hz, 0.1),
            self.on_control
        )

        self.get_logger().info(
            f'[controller] start {hz:.1f} Hz (PID mode)'
        )

    # ================= Callbacks =================

    def on_dx(self, msg):
        self.last_dx = float(msg.data)
        self.last_msg_time = time.time()

    def on_theta(self, msg):

        th = float(msg.data)

        # ===== camθジャンプ検出 =====
        if self.prev_theta is not None:

            d = abs(angdiff(th, self.prev_theta))

            if d > self.cam_jump_th:

                self.off_cnt = self.cam_off_frames

                self.get_logger().warn(
                    f"[cam_jump] |dθ|={math.degrees(d):.1f} deg -> ignore {self.off_cnt} frames"
                )

        self.prev_theta = th

        # ===== 無視期間 =====
        if self.off_cnt > 0:
            self.off_cnt -= 1
            return

        self.last_theta = th
        self.last_msg_time = time.time()

    def on_valid(self, msg):

        self.last_valid = bool(msg.data)
        self.last_msg_time = time.time()

        # vanish OFF時はリセット
        if not self.last_valid:
            self.prev_theta = None
            self.off_cnt = 0

    def ema_update(self, prev, x, alpha):
        if prev is None:
            return x
        return alpha * x + (1.0 - alpha) * prev

    # ================= Main Control =================

    def on_control(self):

        # ---- Startup wait ----
        if time.time() - self.start_time < self.startup_wait_s:

            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.pub_cmd.publish(cmd)
            return

        now = time.time()

        # ---- Params ----
        hz = float(self.get_parameter('control_rate_hz').value)
        dt = 1.0 / max(hz, 1e-6)

        tau = float(self.get_parameter('ema_tau_s').value)
        alpha = dt / (tau + dt) if tau > 0.0 else 1.0

        v_forward = float(self.get_parameter('v_forward').value)
        v_min = float(self.get_parameter('v_min').value)

        force_const = bool(self.get_parameter('force_constant_speed').value)

        Kp = float(self.get_parameter('Kp_dx').value)
        Kt = float(self.get_parameter('K_theta').value)
        Kd = float(self.get_parameter('Kd_dx').value)

        w_soft = float(self.get_parameter('w_soft').value)
        w_max = float(self.get_parameter('w_max').value)

        stale_to = float(self.get_parameter('staleness_timeout_s').value)
        startup_grace = float(self.get_parameter('startup_grace_s').value)
        safety_stop = bool(self.get_parameter('safety_stop_on_stale').value)

        # ---- Input check ----
        age = float('inf') if self.last_msg_time is None else (now - self.last_msg_time)

        has_input = (self.last_dx is not None) and (self.last_theta is not None)

        is_stale = (age > stale_to)

        within_grace = (now - self.start_time) < startup_grace

        # ---- Output ----
        v_cmd = 0.0
        w_cmd = 0.0

        # ================= MAIN PID =================
        if has_input and (not is_stale):

            # EMA
            self.dx_ema = self.ema_update(self.dx_ema, self.last_dx, alpha)
            self.theta_ema = self.ema_update(self.theta_ema, self.last_theta, alpha)

            # D term
            dx_dot = 0.0
            if self.prev_dx_ema is not None and dt > 1e-6:
                dx_dot = (self.dx_ema - self.prev_dx_ema) / dt

            self.prev_dx_ema = self.dx_ema

            # PID-like control
            w_cmd = -(
                Kp * self.dx_ema +
                Kt * self.theta_ema +
                Kd * dx_dot
            )

            # Speed control
            if abs(w_cmd) > w_soft:
                v_cmd = max(v_min, v_forward * 0.75)
            else:
                v_cmd = v_forward

            # Clamp
            w_cmd = max(-w_max, min(w_max, w_cmd))

        # ================= FAIL SAFE =================
        else:

            if force_const or within_grace:
                v_cmd = v_forward
                w_cmd = 0.0

            else:
                if safety_stop and is_stale and (not within_grace):
                    v_cmd = 0.0
                    w_cmd = 0.0
                else:
                    v_cmd = v_min
                    w_cmd = 0.0

        # ---- Publish ----
        cmd = Twist()
        cmd.linear.x = float(v_cmd)
        cmd.angular.z = float(w_cmd)

        self.pub_cmd.publish(cmd)


def main():
    rclpy.init()

    node = RowFollowController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

