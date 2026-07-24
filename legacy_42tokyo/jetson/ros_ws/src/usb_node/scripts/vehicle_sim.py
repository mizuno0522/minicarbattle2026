#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point, Quaternion
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
import transforms3d


class VehicleNode(Node):
    def __init__(self):
        super().__init__('vehicle_node')
        
        # Publishers / Subscribers
        self.marker_pub = self.create_publisher(MarkerArray, 'vehicle_marker_array', 10)
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)

        # Timer
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.update_display)

        # Vehicle dimensions
        self.L = 0.60   # length
        self.W = 0.25   # width
        self.H_body = 0.08
        self.R = 0.07   # tire radius

        # Steering angle (cmd_vel.angular.z = steering angle)
        self.steer_angle = 0.0
        self.MAX_STEER = 0.6  # ±0.6 rad

    def cmd_callback(self, msg: Twist):
        steer = float(msg.angular.z)
        if steer > self.MAX_STEER:
            steer = self.MAX_STEER
        elif steer < -self.MAX_STEER:
            steer = -self.MAX_STEER
        self.steer_angle = steer

    def odom_callback(self, msg: Odometry):
        # 必要ならここで速度などを参照できるが、描画には不要
        pass

    def update_display(self):
        now = self.get_clock().now().to_msg()
        ma = MarkerArray()

        # Body parts
        bed = self.create_piece(
            0, Marker.CUBE,
            [self.L*0.4, self.W, self.H_body],
            [self.L*0.3, 0.0, self.H_body/2 + self.R],
            [0, 0, 0, 1],
            [0.0, 0.8, 0.0, 1.0]
        )
        ma.markers.append(self.transform_marker(bed, now))

        cabin = self.create_piece(
            1, Marker.CUBE,
            [self.L*0.45, self.W*0.95, self.H_body*1.8],
            [-self.L*0.05, 0.0, self.H_body + self.R],
            [0, 0, 0, 1],
            [1.0, 0.0, 0.0, 1.0]
        )
        ma.markers.append(self.transform_marker(cabin, now))

        bonnet = self.create_piece(
            2, Marker.CUBE,
            [self.L*0.25, self.W*0.8, self.H_body],
            [-self.L*0.35, 0.0, self.H_body/2 + self.R],
            [0, 0, 0, 1],
            [1.0, 0.0, 0.0, 1.0]
        )
        ma.markers.append(self.transform_marker(bonnet, now))

        # Tires
        tire_configs = [
            {"id": 3, "pos": [self.L*0.35,  self.W*0.55], "is_steer": True},   # FL
            {"id": 4, "pos": [self.L*0.35, -self.W*0.55], "is_steer": True},   # FR
            {"id": 5, "pos": [-self.L*0.35,  self.W*0.55], "is_steer": False}, # RL
            {"id": 6, "pos": [-self.L*0.35, -self.W*0.55], "is_steer": False}, # RR
        ]

        for config in tire_configs:
            q_base = transforms3d.euler.euler2quat(1.57, 0, 0)
            s_angle = self.steer_angle if config["is_steer"] else 0.0
            q_steer = transforms3d.euler.euler2quat(0, 0, s_angle)
            q_combined = transforms3d.quaternions.qmult(q_steer, q_base)

            tire = self.create_piece(
                config["id"], Marker.CYLINDER,
                [self.R*2, self.R*2, 0.06],
                [config["pos"][0], config["pos"][1], self.R],
                [q_combined[1], q_combined[2], q_combined[3], q_combined[0]],
                [0.1, 0.1, 0.1, 1.0]
            )
            ma.markers.append(self.transform_marker(tire, now))

        self.marker_pub.publish(ma)

    def create_piece(self, id, type, scale, local_pos, local_orient, color):
        m = Marker()
        m.header.frame_id = "base_link"
        m.ns = "truck"
        m.id = id
        m.type = type
        m.action = Marker.ADD

        m.scale.x = float(scale[0])
        m.scale.y = float(scale[1])
        m.scale.z = float(scale[2])

        m.pose.position = Point(
            x=float(local_pos[0]),
            y=float(local_pos[1]),
            z=float(local_pos[2])
        )

        m.pose.orientation = Quaternion(
            x=float(local_orient[0]),
            y=float(local_orient[1]),
            z=float(local_orient[2]),
            w=float(local_orient[3])
        )

        m.color.r = float(color[0])
        m.color.g = float(color[1])
        m.color.b = float(color[2])
        m.color.a = float(color[3])

        return m

    def transform_marker(self, marker, stamp):
        marker.header.stamp = stamp
        return marker


def main():
    rclpy.init()
    node = VehicleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
