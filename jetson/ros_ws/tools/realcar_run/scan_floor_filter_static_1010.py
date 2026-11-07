#!/usr/bin/env python3
"""/scan_raw → /scan。LiDAR が前下がりで床を拾うあいだの応急: 床の線より先 (x > a + b*y) の点を捨てる。
enable:=false なら素通し。動かしたまま ros2 param set /scan_floor_filter enable true で切り替えられる。"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class F(Node):
    def __init__(self):
        super().__init__('scan_floor_filter')
        self.declare_parameter('enable', False)
        self.declare_parameter('a', 1.45)
        self.declare_parameter('b', -0.66)
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_raw', self.cb, qos_profile_sensor_data)
        self.ang = None

    def cb(self, m):
        if self.get_parameter('enable').value:
            r = np.asarray(m.ranges, dtype=np.float32)
            if self.ang is None or self.ang.size != r.size:
                self.ang = m.angle_min + np.arange(r.size) * m.angle_increment
                self.c, self.s = np.cos(self.ang), np.sin(self.ang)
            a = float(self.get_parameter('a').value)
            b = float(self.get_parameter('b').value)
            with np.errstate(invalid='ignore'):
                far = r * self.c > a + b * r * self.s
            r[far] = math.inf
            m.ranges = r.tolist()
        self.pub.publish(m)


rclpy.init()
rclpy.spin(F())
