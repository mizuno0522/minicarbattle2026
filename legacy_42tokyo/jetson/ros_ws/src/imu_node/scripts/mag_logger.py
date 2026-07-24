#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import MagneticField
from rclpy.qos import qos_profile_sensor_data

import csv
import os
from datetime import datetime


class MagLogger(Node):
    def __init__(self):
        super().__init__('mag_logger')

        # ---- Subscribe to raw magnetometer data ----
        self.sub = self.create_subscription(
            MagneticField,
            '/imu/mag_raw',
            self.callback,
            qos_profile_sensor_data
        )

        # ---- Create log file ----
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = f'mag_raw_{ts}.csv'
        self.filepath = os.path.join(os.getcwd(), filename)

        self.file = open(self.filepath, 'w', newline='')
        self.writer = csv.writer(self.file)

        # CSV header
        self.writer.writerow(['timestamp', 'mx', 'my', 'mz'])

        self.get_logger().info(f'MagLogger started. Logging to {self.filepath}')

        # ---- Optional: rate limiting (10Hz) ----
        # self.last_time = self.get_clock().now()

    def callback(self, msg: MagneticField):

        # ---- Optional rate limiting ----
        # now = self.get_clock().now()
        # if (now - self.last_time).nanoseconds < 1e8:  # 0.1 sec = 10Hz
        #     return
        # self.last_time = now

        # ---- Extract magnetic field values ----
        mx = msg.magnetic_field.x
        my = msg.magnetic_field.y
        mz = msg.magnetic_field.z

        # ---- Timestamp (float seconds) ----
        t = datetime.now().timestamp()

        # ---- Write to CSV ----
        self.writer.writerow([t, mx, my, mz])
        self.file.flush()  # ensure safe write

    def destroy_node(self):
        self.get_logger().info('MagLogger stopped.')
        self.file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = MagLogger()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
