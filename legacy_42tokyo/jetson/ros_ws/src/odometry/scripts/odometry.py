#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from geometry_msgs.msg import TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Float64, Bool
from tf2_ros import TransformBroadcaster
import transforms3d


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')

        # パラメータ
        self.declare_parameter('yaw_filter_alpha', 0.2)
        self.declare_parameter('vel_time_constant', 0.15)
        self.declare_parameter('yaw_rate_time_constant', 0.1)

        self.alpha = self.get_parameter('yaw_filter_alpha').value
        self.tau_v = self.get_parameter('vel_time_constant').value
        self.tau_w = self.get_parameter('yaw_rate_time_constant').value

        # 状態
        self.x, self.y, self.yaw = -2.5, 2.2, 0.0
        self.yaw_raw = 0.0

        # 距離
        self.distance = 0.0
        self.ds_from_usb = 0.0

        # 速度
        self.v = 0.0
        self.w = 0.0
        self.yaw_rate_raw = 0.0

        self.last_time = self.get_clock().now()

        # 購読
        self.create_subscription(Float32, '/wheel_distance', self.dist_cb, 10)
        self.create_subscription(Quaternion, '/imu/orientation', self.imu_orientation_cb, 10)
        self.create_subscription(Float32, '/imu/yaw_rate', self.imu_yaw_rate_cb, 10)
        self.create_subscription(Bool, '/reset', self.reset_cb, 10)

        # Publish
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_dist = self.create_publisher(Float64, '/distance', 10)

        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(0.02, self.update)

        self.get_logger().info("OdometryNode started.")

    # ---------------------------------------------------------
    # USBNode → 区間距離 ds
    # ---------------------------------------------------------
    def dist_cb(self, msg: Float32):
        self.ds_from_usb += msg.data
        self.distance += abs(msg.data)

    # ---------------------------------------------------------
    # IMU orientation
    # ---------------------------------------------------------
    def imu_orientation_cb(self, msg: Quaternion):
        quat = [msg.w, msg.x, msg.y, msg.z]
        _, _, yaw = transforms3d.euler.quat2euler(quat)
        self.yaw_raw = yaw

    # ---------------------------------------------------------
    # IMU yaw rate
    # ---------------------------------------------------------
    def imu_yaw_rate_cb(self, msg: Float32):
        self.yaw_rate_raw = msg.data

    # ---------------------------------------------------------
    # Reset
    # ---------------------------------------------------------
    def reset_cb(self, msg: Bool):
        if not msg.data:
            return

        self.get_logger().info("Odometry reset.")

        self.x, self.y, self.yaw = -2.5, 2.2, 0.0
        self.distance = 0.0
        self.ds_from_usb = 0.0
        self.v = 0.0
        self.w = 0.0
        self.yaw_raw = 0.0
        self.last_time = self.get_clock().now()

    # ---------------------------------------------------------
    # メイン更新
    # ---------------------------------------------------------
    def update(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds * 1e-9
        self.last_time = current_time

        if dt <= 0.0:
            return

        # yaw LPF
        self.yaw = self.alpha * self.yaw_raw + (1.0 - self.alpha) * self.yaw

        # ds
        ds = self.ds_from_usb
        self.ds_from_usb = 0.0

        # 速度推定
        v_meas = ds / dt if dt > 0 else 0.0
        self.v += (v_meas - self.v) * dt / self.tau_v

        w_meas = self.yaw_rate_raw
        self.w += (w_meas - self.w) * dt / self.tau_w

        # 位置更新
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)

        # TF 時刻
        stamp = current_time.to_msg()
        future_stamp = (current_time + Duration(seconds=0.1)).to_msg()

        q = transforms3d.euler.euler2quat(0, 0, self.yaw)

        # Odometry
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.w = q[0]
        odom.pose.pose.orientation.x = q[1]
        odom.pose.pose.orientation.y = q[2]
        odom.pose.pose.orientation.z = q[3]

        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.w

        self.pub_odom.publish(odom)

        # TF map→odom
        t_map_odom = TransformStamped()
        t_map_odom.header.stamp = future_stamp
        t_map_odom.header.frame_id = "map"
        t_map_odom.child_frame_id = "odom"
        t_map_odom.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t_map_odom)

        # TF odom→base_link
        t_odom_base = TransformStamped()
        t_odom_base.header.stamp = future_stamp
        t_odom_base.header.frame_id = "odom"
        t_odom_base.child_frame_id = "base_link"
        t_odom_base.transform.translation.x = self.x
        t_odom_base.transform.translation.y = self.y
        t_odom_base.transform.rotation.w = q[0]
        t_odom_base.transform.rotation.x = q[1]
        t_odom_base.transform.rotation.y = q[2]
        t_odom_base.transform.rotation.z = q[3]
        self.tf_broadcaster.sendTransform(t_odom_base)

        # 累積距離
        dmsg = Float64()
        dmsg.data = self.distance
        self.pub_dist.publish(dmsg)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
