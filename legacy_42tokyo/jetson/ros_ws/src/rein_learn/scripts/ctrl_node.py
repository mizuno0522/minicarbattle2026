#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from std_msgs.msg import Int32
from stable_baselines3 import PPO
import numpy as np
import os

class ControllerNode(Node):
    def __init__(self):
        super().__init__('rl_controller')

        # -----------------------------
        # PPO モデル読み込み
        # -----------------------------
        pkg_share = get_package_share_directory("rein_learn")
        model_path = os.path.join(pkg_share, 'model', "model.zip")
        if not os.path.exists(model_path):
            raise FileNotFoundError(f"RL model not found: {model_path}")

        self.model = PPO.load(model_path)
        self.get_logger().info(f"Loaded RL model: {model_path}")

        # -----------------------------
        # センサー値
        # -----------------------------
        self.distances = {
            "front_center": float('inf'),
            "front_left":   float('inf'),
            "front_right":  float('inf'),
            "side_left":    float('inf'),
            "side_right":   float('inf'),
        }

        # path_state（0=STOP, 1=RUN, 2=AVOID）
        self.path_state = 0

        # path_node からの回避用 Twist
        self.raw_cmd = Twist()

        # Subscriber
        for name in self.distances.keys():
            self.create_subscription(
                Range,
                f'/sonar/{name}',
                lambda msg, n=name: self.range_callback(msg, n),
                10
            )

        self.create_subscription(Int32, '/path_state', self.path_state_callback, 10)
        self.create_subscription(Twist, '/cmd_vel_raw', self.raw_cmd_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Timer（10Hz）
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("RL ControllerNode started.")

    # -----------------------------
    # Callbacks
    # -----------------------------
    def range_callback(self, msg, name):
        self.distances[name] = msg.range

    def path_state_callback(self, msg: Int32):
        self.path_state = msg.data

    def raw_cmd_callback(self, msg: Twist):
        self.raw_cmd = msg

    # -----------------------------
    # 観測ベクトル生成（MiniCarEnv と同じ正規化）
    # -----------------------------
    def build_observation(self):
        obs = np.array([
            self.distances["front_center"],
            self.distances["front_left"],
            self.distances["front_right"],
            self.distances["side_left"],
            self.distances["side_right"],
        ], dtype=np.float32)

        # 0〜2m → 0〜1 に正規化
        obs = np.clip(obs, 0.0, 2.0) / 2.0
        return obs

    # -----------------------------
    # Main control loop
    # -----------------------------
    def control_loop(self):
        twist = Twist()

        # STOP（path_node が停止指示）
        if self.path_state == 0:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.cmd_pub.publish(twist)
            return

        # AVOID（path_node の /cmd_vel_raw に従う）
        if self.path_state == 2:
            self.cmd_pub.publish(self.raw_cmd)
            self.get_logger().info(
                f"AVOID mode: raw_cmd v={self.raw_cmd.linear.x:.2f}, w={self.raw_cmd.angular.z:.2f}"
            )
            return

        # RUN（RL 推論）
        obs = self.build_observation()
        action, _ = self.model.predict(obs, deterministic=True)

        # -----------------------------
        # 行動スケーリング（学習内容を壊さない最大値制限）
        # -----------------------------
        linear = float(action[0])
        angular = float(action[1])

        # 実機の最大速度・最大角速度に合わせる
        linear = np.clip(linear, -1.0, 1.0) * 0.5     # 最大 0.5 m/s
        angular = np.clip(angular, -1.0, 1.0) * 1.0   # 最大 1.0 rad/s

        twist.linear.x = linear
        twist.angular.z = angular

        self.cmd_pub.publish(twist)

        self.get_logger().info(
            f"RL cmd_vel: v={linear:.2f}, w={angular:.2f}, obs={obs}"
        )

def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
