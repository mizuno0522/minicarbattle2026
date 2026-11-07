#!/usr/bin/env python3
"""/sim/odom_truth → TF odom→base_link_truth (外から立てた RViz で車を真値の位置に描くため、表示専用 2026-11-07)"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
class T(Node):
    def __init__(self):
        super().__init__('truth_tf'); self.b = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/sim/odom_truth', self.cb, 10)
    def cb(self, m):
        t = TransformStamped(); t.header = m.header; t.header.frame_id = 'odom'; t.child_frame_id = 'base_link_truth'
        p = m.pose.pose; t.transform.translation.x = p.position.x; t.transform.translation.y = p.position.y
        t.transform.rotation = p.orientation; self.b.sendTransform(t)
rclpy.init(); rclpy.spin(T())
