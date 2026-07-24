#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
import math

class PDController(Node):
    def __init__(self):
        super().__init__('pd_controller')

        # 目標距離 [m]
        self.target_dist = 0.25  # 左壁との理想距離
        self.k_p = 2.0
        self.k_d = 0.5

        # センサー値と微分用の前回値
        self.sl = None
        self.prev_error = 0.0

        # 超音波 5本
        self.sonar_topics = {
            "front_center": "/sonar/front_center",
            "front_left": "/sonar/front_left",
            "front_right": "/sonar/front_right",
            "side_left": "/sonar/side_left",
            "side_right": "/sonar/side_right",
        }

        for name, topic in self.sonar_topics.items():
            self.create_subscription(
                Range,
                topic,
                lambda msg, n=name: self.sonar_cb(msg, n),
                10
            )

        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # 制御ループ（20Hz）
        self.create_timer(0.05, self.control_loop)

    def sonar_cb(self, msg: Range, name: str):
        if name == "side_left":
            self.sl = msg.range

    def odom_cb(self, msg: Odometry):
        # ここでは特に使わないが、必要ならコース進捗などに使える
        pass

    def control_loop(self):
        if self.sl is None:
            return

        # 左壁との距離誤差
        error = self.sl - self.target_dist
        d_error = error - self.prev_error
        self.prev_error = error

        # PD制御でステアリング決定
        steering = -(self.k_p * error + self.k_d * d_error)
        steering = max(-1.0, min(1.0, steering))

        # とりあえず一定速度で前進
        throttle = 0.4  # 速すぎるようなら0.2〜0.3に

        twist = Twist()
        twist.linear.x = throttle
        twist.angular.z = steering
        self.cmd_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = PDController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()

