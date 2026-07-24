#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import numpy as np
from collections import deque

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range

import torch
import torch.nn as nn


# ============================================================
# BC モデル（あなたの BCPolicy と同じ構造）
# ============================================================
class BCPolicy(nn.Module):
    def __init__(self, obs_dim=8, act_dim=2):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 64),
            nn.Tanh(),
            nn.Linear(64, 64),
            nn.Tanh(),
            nn.Linear(64, act_dim)
        )

    def forward(self, x):
        return self.net(x)


# ============================================================
# BC 制御ノード
# ============================================================
class BCController(Node):
    def __init__(self):
        super().__init__("bc_controller")

        # ---- BC モデル読み込み ----
        self.model = BCPolicy()
        self.model.load_state_dict(torch.load("models/bc_policy.pth", map_location="cpu"))
        self.model.eval()
        self.get_logger().info("Loaded BC policy.")

        # ---- センサー値 ----
        self.fc = None
        self.fl = None
        self.fr = None
        self.sl = None
        self.sr = None

        # ---- 位置・姿勢 ----
        self.x = None
        self.y = None
        self.yaw = None

        # ---- 購読 ----
        self.create_subscription(Range, "/sonar/front_center", self.cb_fc, 10)
        self.create_subscription(Range, "/sonar/front_left", self.cb_fl, 10)
        self.create_subscription(Range, "/sonar/front_right", self.cb_fr, 10)
        self.create_subscription(Range, "/sonar/side_left", self.cb_sl, 10)
        self.create_subscription(Range, "/sonar/side_right", self.cb_sr, 10)
        self.create_subscription(Odometry, "/odom", self.cb_odom, 10)

        # ---- publish ----
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # ---- 制御ループ（20Hz）----
        self.create_timer(0.05, self.control_loop)

    # ============================================================
    # コールバック
    # ============================================================
    def cb_fc(self, msg): self.fc = msg.range
    def cb_fl(self, msg): self.fl = msg.range
    def cb_fr(self, msg): self.fr = msg.range
    def cb_sl(self, msg): self.sl = msg.range
    def cb_sr(self, msg): self.sr = msg.range

    def cb_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = self._quat_to_yaw(q)

    # ============================================================
    # 制御ループ
    # ============================================================
    def control_loop(self):
        # 必要な情報が揃っていなければ何もしない
        if None in (self.fc, self.fl, self.fr, self.sl, self.sr, self.x, self.y, self.yaw):
            return

        # ---- obs を作る（RLenv と同じ順番）----
        obs = np.array([
            self.fc, self.fl, self.fr, self.sl, self.sr,
            self.x, self.y, self.yaw
        ], dtype=np.float32)

        obs_t = torch.from_numpy(obs).unsqueeze(0)  # shape (1,8)

        # ---- BC の出力 ----
        with torch.no_grad():
            act = self.model(obs_t).squeeze(0).numpy()

        throttle = float(act[0])
        steering = float(act[1])

        # ---- publish ----
        twist = Twist()
        twist.linear.x = throttle
        twist.angular.z = steering
        self.cmd_pub.publish(twist)

    # ============================================================
    # クォータニオン → yaw
    # ============================================================
    def _quat_to_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)


# ============================================================
# main
# ============================================================
def main(args=None):
    rclpy.init(args=args)
    node = BCController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()