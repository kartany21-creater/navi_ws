#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Float64, Bool as BoolMsg


class RowFollowPurePursuit(Node):
    def __init__(self):
        super().__init__('row_follow_pure_pursuit')

        # === パラメータ ======================================================
        # Pure Pursuit の基本パラメータ
        self.declare_parameter('lookahead_distance', 0.7)   # Ld[m]

        # 前進速度
        self.declare_parameter('v_forward', 0.07)
        self.declare_parameter('v_min', 0.06)
        self.declare_parameter('force_constant_speed', True)

        # 制御周期
        self.declare_parameter('control_rate_hz', 10.0)

        # 平滑化（EMA）
        self.declare_parameter('ema_tau_s', 0.5)

        # 角速度制限
        self.declare_parameter('w_soft', 0.4)
        self.declare_parameter('w_max', 0.6)

        # 入力ステータスチェック
        self.declare_parameter('staleness_timeout_s', 1.0)
        self.declare_parameter('startup_wait_s', 8.0)
        self.declare_parameter('startup_grace_s', 1.5)
        self.declare_parameter('safety_stop_on_stale', False)

        # ★ cmd_vel 出力先（FSMゲート前提）
        self.declare_parameter('cmd_vel_topic', '/cmd_vel/row_follow')

        # === サブスクライブ ==================================================
        self.sub_dx = self.create_subscription(
            Float32, '/cam_dx', self.on_dx, 10
        )
        self.sub_theta = self.create_subscription(
            Float64, 'row_follow/theta_rad', self.on_theta, 10
        )
        self.sub_valid = self.create_subscription(
            BoolMsg, '/cam/vanish_valid', self.on_valid, 10
        )

        # === パブリッシュ ====================================================
        cmd_topic = self.get_parameter('cmd_vel_topic').value
        self.pub_cmd = self.create_publisher(Twist, cmd_topic, 10)

        # === 内部状態 =========================================================
        self.last_dx = None
        self.last_theta = None
        self.last_valid = False
        self.last_msg_time = None

        # 平滑化用
        self.dx_ema = None

        # 起動時間
        self.start_time = time.time()

        # タイマ
        hz = float(self.get_parameter('control_rate_hz').value)
        self.timer = self.create_timer(
            1.0 / max(hz, 0.1), self.on_control
        )

        self.get_logger().info(
            '[PP] Pure Pursuit controller started (cmd_vel -> row_follow).'
        )

    # === コールバック ==========================================================
    def on_dx(self, msg: Float32):
        self.last_dx = float(msg.data)
        self.last_msg_time = time.time()

    def on_theta(self, msg: Float64):
        # Pure Pursuit は θ を直接使わない
        self.last_theta = float(msg.data)
        self.last_msg_time = time.time()

    def on_valid(self, msg: BoolMsg):
        self.last_valid = bool(msg.data)
        self.last_msg_time = time.time()

    def ema_update(self, prev, x, alpha):
        return x if prev is None else (alpha * x + (1 - alpha) * prev)

    # === メイン制御 ============================================================
    def on_control(self):
        now = time.time()

        # パラメータ読み出し
        Ld = float(self.get_parameter('lookahead_distance').value)
        v_forward = float(self.get_parameter('v_forward').value)
        v_min = float(self.get_parameter('v_min').value)
        v_const = bool(self.get_parameter('force_constant_speed').value)

        tau = float(self.get_parameter('ema_tau_s').value)
        dt = 1.0 / float(self.get_parameter('control_rate_hz').value)
        alpha = dt / (tau + dt)

        stale_to = float(self.get_parameter('staleness_timeout_s').value)
        startup_wait = float(self.get_parameter('startup_wait_s').value)
        startup_grace = float(self.get_parameter('startup_grace_s').value)
        safety_stop = bool(self.get_parameter('safety_stop_on_stale').value)

        w_soft = float(self.get_parameter('w_soft').value)
        w_max = float(self.get_parameter('w_max').value)

        # --- 起動後の待ち時間 ---
        if now - self.start_time < startup_wait:
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.pub_cmd.publish(cmd)
            return

        # 入力チェック
        has_input = self.last_dx is not None
        age = float('inf') if self.last_msg_time is None else (now - self.last_msg_time)
        is_stale = (age > stale_to)
        within_grace = (now - self.start_time) < startup_grace

        v_cmd = 0.0
        w_cmd = 0.0

        if has_input and not is_stale and self.last_valid:
            # 平滑化
            self.dx_ema = self.ema_update(self.dx_ema, self.last_dx, alpha)
            dx = self.dx_ema

            # Pure Pursuit 曲率
            kappa = 2.0 * dx / (Ld * Ld)

            # 角速度
            w_cmd = v_forward * kappa

            # ソフト制限
            if abs(w_cmd) > w_soft:
                v_cmd = max(v_min, v_forward * 0.75)
            else:
                v_cmd = v_forward

            # ハード制限
            w_cmd = max(-w_max, min(w_max, w_cmd))

        else:
            if v_const or within_grace:
                v_cmd = v_forward
                w_cmd = 0.0
            else:
                if safety_stop and is_stale:
                    v_cmd = 0.0
                    w_cmd = 0.0
                else:
                    v_cmd = v_min
                    w_cmd = 0.0

        # publish
        msg = Twist()
        msg.linear.x = float(v_cmd)
        msg.angular.z = float(w_cmd)
        self.pub_cmd.publish(msg)


def main():
    rclpy.init()
    node = RowFollowPurePursuit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

