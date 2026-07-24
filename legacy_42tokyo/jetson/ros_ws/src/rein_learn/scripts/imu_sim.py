#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Quaternion, Twist
from std_msgs.msg import Bool
import math
import random
from collections import deque


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class ImuSim(Node):
    def __init__(self):
        super().__init__('imu_sim')

        # パラメータ
        self.declare_parameter("delay_sec", 0.05)      # IMU 遅延
        self.declare_parameter("noise_std", 0.003)     # ガウスノイズ
        self.declare_parameter("noise_uniform", 0.002) # 一様ノイズ
        self.declare_parameter("bias_walk", 0.0002)    # バイアスランダムウォーク
        self.declare_parameter("wheelbase", 0.60)      # シミュレータ車両のホイールベース [m]

        self.delay_sec = float(self.get_parameter("delay_sec").value)
        self.noise_std = float(self.get_parameter("noise_std").value)
        self.noise_uniform = float(self.get_parameter("noise_uniform").value)
        self.bias_walk = float(self.get_parameter("bias_walk").value)
        self.L = float(self.get_parameter("wheelbase").value)

        # 状態
        self.yaw = 0.0
        self.bias = 0.0
        self.last_time = self.get_clock().now()

        # 遅延バッファ
        self.update_dt = 0.02
        self.buffer_len = max(1, int(self.delay_sec / self.update_dt))
        self.delay_buffer = deque([0.0] * self.buffer_len, maxlen=self.buffer_len)

        # cmd_vel
        self.current_cmd = Twist()

        # 通信
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.create_subscription(Bool, '/reset', self.reset_cb, 10)
        self.pub = self.create_publisher(Quaternion, '/imu/orientation', 10)

        # タイマー
        self.timer = self.create_timer(self.update_dt, self.update)

        self.get_logger().info(
            f"ImuSim (Ackermann) started: L={self.L}, delay={self.delay_sec}s"
        )

    def cmd_cb(self, msg: Twist):
        self.current_cmd = msg

    def reset_cb(self, msg: Bool):
        self.get_logger().info("imu_sim: Reset message received!!")
        self.yaw = 0.0
        self.bias = 0.0
        self.last_time = self.get_clock().now()
        self.delay_buffer = deque([0.0] * self.buffer_len, maxlen=self.buffer_len)      
                    
    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if dt <= 0:
            return

        v = self.current_cmd.linear.x
        delta = self.current_cmd.angular.z

        # 自転車モデルによるヨー角速度
        if abs(self.L) > 1e-6:
            yaw_rate = (v / self.L) * math.tan(delta)
        else:
            yaw_rate = 0.0

        # yaw 積分 + 正規化
        self.yaw += yaw_rate * dt
        self.yaw = normalize_angle(self.yaw)

        # バイアス・ノイズ
        self.bias += random.uniform(-self.bias_walk, self.bias_walk)
        noise = random.gauss(0, self.noise_std) \
                + random.uniform(-self.noise_uniform, self.noise_uniform)

        yaw_measured = self.yaw + self.bias + noise

        # 遅延
        self.delay_buffer.append(yaw_measured)
        yaw_delayed = self.delay_buffer[0]

        # Quaternion 変換（Z軸回り）
        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(yaw_delayed / 2.0)
        q.w = math.cos(yaw_delayed / 2.0)

        self.pub.publish(q)


def main(args=None):
    rclpy.init(args=args)
    node = ImuSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
