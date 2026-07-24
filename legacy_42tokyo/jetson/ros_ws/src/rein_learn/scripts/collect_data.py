#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist
import numpy as np
import math
import time
import os

class DataCollector(Node):
    def __init__(self):
        super().__init__('data_collector')

        # センサー値
        self.sonar = {
            "front_center": None,
            "front_left": None,
            "front_right": None,
            "side_left": None,
            "side_right": None,
        }
        self.odom = None
        self.last_cmd = Twist()  # PD制御が出した行動

        # サブスクライブ
        for name, topic in {
            "front_center": "/sonar/front_center",
            "front_left": "/sonar/front_left",
            "front_right": "/sonar/front_right",
            "side_left": "/sonar/side_left",
            "side_right": "/sonar/side_right",
        }.items():
            self.create_subscription(
                Range, topic,
                lambda msg, n=name: self.sonar_cb(msg, n),
                10
            )

        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)

        # ログバッファ
        self.obs_buf = []
        self.act_buf = []

        # 収集ループ（20Hz）
        self.create_timer(0.05, self.collect_step)

        # 出力先
        os.makedirs("models", exist_ok=True)
        self.out_path = "models/dataset.npz"

    def sonar_cb(self, msg: Range, name: str):
        self.sonar[name] = msg.range

    def odom_cb(self, msg: Odometry):
        self.odom = msg

    def cmd_cb(self, msg: Twist):
        self.last_cmd = msg

    def collect_step(self):
        # 観測が揃っていないならスキップ
        if self.odom is None or any(v is None for v in self.sonar.values()):
            return

        fc = self.sonar["front_center"]
        fl = self.sonar["front_left"]
        fr = self.sonar["front_right"]
        sl = self.sonar["side_left"]
        sr = self.sonar["side_right"]

        x = self.odom.pose.pose.position.x
        y = self.odom.pose.pose.position.y
        q = self.odom.pose.pose.orientation
        yaw = self._quat_to_yaw(q)

        obs = np.array([fc, fl, fr, sl, sr, x, y, yaw], dtype=np.float32)

        throttle = float(self.last_cmd.linear.x)
        steering = float(self.last_cmd.angular.z)
        act = np.array([throttle, steering], dtype=np.float32)

        self.obs_buf.append(obs)
        self.act_buf.append(act)

        # 適当なタイミングで保存（例: 1万ステップごと）
        if len(self.obs_buf) % 10000 == 0:
            self.save()

    def save(self):
        obs = np.stack(self.obs_buf)
        act = np.stack(self.act_buf)
        np.savez(self.out_path, obs=obs, act=act)
        self.get_logger().info(f"Saved dataset to {self.out_path}, N={len(obs)}")

    def _quat_to_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

def main(args=None):
    rclpy.init(args=args)
    node = DataCollector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
