#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion
from madgwick import MadgwickAHRS

class ImuFilterNode(Node):
    def __init__(self):
        super().__init__('madgwick')

        # Madgwickフィルタ初期化（50Hz想定）
        self.filter = MadgwickAHRS(sample_period=1.0 / 50.0, beta=0.1)

        # Subscriber作成
        self.subscription = self.create_subscription(
            Imu,
            '/imu/data_raw',
            self.imu_callback,
            10
        )

        # Publisher作成
        self.publisher_ = self.create_publisher(
            Quaternion,
            '/imu/orientation',
            10
        )

    def imu_callback(self, msg):
        # 加速度と角速度の取得
        ax, ay, az = msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z
        gx, gy, gz = msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z

        # フィルタ更新
        q = self.filter.update_imu(gx, gy, gz, ax, ay, az)

        # Quaternionメッセージ作成
        quat_msg = Quaternion()
        quat_msg.w = q[0]
        quat_msg.x = q[1]
        quat_msg.y = q[2]
        quat_msg.z = q[3]

        # パブリッシュ
        self.publisher_.publish(quat_msg)

def main():
    rclpy.init()
    node = ImuFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
