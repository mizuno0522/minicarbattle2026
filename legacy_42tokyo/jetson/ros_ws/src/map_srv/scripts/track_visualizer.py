#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
import math
import time


class TrackVisualizer(Node):
    def __init__(self):
        super().__init__('track_visualizer')

        # パラメータ
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('max_points', 3000)
        self.declare_parameter('line_width', 0.05)
        self.declare_parameter('v_min', 0.0)
        self.declare_parameter('v_max', 1.0)

        self.frame_id = self.get_parameter('frame_id').value
        self.max_points = self.get_parameter('max_points').value
        self.line_width = self.get_parameter('line_width').value
        self.v_min = self.get_parameter('v_min').value
        self.v_max = self.get_parameter('v_max').value

        # Publisher
        self.marker_pub = self.create_publisher(MarkerArray, '/track_marker_array', 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # LINE_STRIP 用データ
        self.track_line = Marker()
        self.track_line.header.frame_id = self.frame_id
        self.track_line.ns = "track_line"
        self.track_line.id = 1
        self.track_line.type = Marker.LINE_STRIP
        self.track_line.action = Marker.ADD
        self.track_line.scale.x = self.line_width
        self.track_line.color.a = 1.0  # alpha は colors[] にも必要
        self.track_line.pose.orientation.w = 1.0

        # ラップタイム
        self.lap_start_time = time.time()
        self.last_x = None
        self.last_y = None
        self.lap_count = 0

        self.get_logger().info("TrackVisualizer (LINE_STRIP version) started.")

    # ---------------------------------------------------------
    # Odometry callback
    # ---------------------------------------------------------
    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        speed = math.sqrt(vx**2 + vy**2)

        # ------------------------------
        # 1. LINE_STRIP 軌跡（速度カラーリング）
        # ------------------------------
        r, g, b = self.speed_to_color(speed)

        p = Point()
        p.x = x
        p.y = y
        p.z = 0.0
        self.track_line.points.append(p)

        c = ColorRGBA()
        c.r = r
        c.g = g
        c.b = b
        c.a = 1.0
        self.track_line.colors.append(c)

        # 古い点を削除
        if len(self.track_line.points) > self.max_points:
            self.track_line.points.pop(0)
            self.track_line.colors.pop(0)

        # ------------------------------
        # 2. 現在位置の黒点
        # ------------------------------
        current_marker = Marker()
        current_marker.header.frame_id = self.frame_id
        current_marker.header.stamp = msg.header.stamp
        current_marker.ns = "current_pos"
        current_marker.id = 999999
        current_marker.type = Marker.SPHERE
        current_marker.action = Marker.ADD
        current_marker.pose.position.x = x
        current_marker.pose.position.y = y
        current_marker.pose.position.z = 0.05
        current_marker.scale.x = self.line_width * 3.0
        current_marker.scale.y = self.line_width * 3.0
        current_marker.scale.z = self.line_width * 3.0
        current_marker.color.r = 0.0
        current_marker.color.g = 0.0
        current_marker.color.b = 0.0
        current_marker.color.a = 1.0

        # ------------------------------
        # 3. ラップタイム計測
        # ------------------------------
        lap_time = time.time() - self.lap_start_time

        if self.last_x is not None:
            if abs(x) < 0.2 and abs(y) < 0.2 and (abs(self.last_x) > 0.5 or abs(self.last_y) > 0.5):
                self.lap_count += 1
                self.lap_start_time = time.time()
                lap_time = 0.0

        self.last_x = x
        self.last_y = y

        # ------------------------------
        # 4. ラップタイム TextMarker
        # ------------------------------
        text = Marker()
        text.header.frame_id = self.frame_id
        text.header.stamp = msg.header.stamp
        text.ns = "lap_time"
        text.id = 888888
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = x + 0.5
        text.pose.position.y = y + 0.5
        text.pose.position.z = 0.3
        text.scale.z = 0.25
        text.color.r = 1.0
        text.color.g = 1.0
        text.color.b = 1.0
        text.color.a = 1.0
        text.text = f"LAP: {self.lap_count}  TIME: {lap_time:.2f}s"

        # ------------------------------
        # 5. カラーバー
        # ------------------------------
        legend = self.create_colorbar(msg.header.stamp)

        # ------------------------------
        # Publish
        # ------------------------------
        ma = MarkerArray()
        ma.markers = [self.track_line, current_marker, text] + legend
        self.marker_pub.publish(ma)

    # ---------------------------------------------------------
    # Speed → Color（青→黄→赤）
    # ---------------------------------------------------------
    def speed_to_color(self, speed):
        t = (speed - self.v_min) / (self.v_max - self.v_min)
        t = max(0.0, min(t, 1.0))

        if t < 0.5:
            k = t / 0.5
            r = k
            g = k
            b = 1.0 - k
        else:
            k = (t - 0.5) / 0.5
            r = 1.0
            g = 1.0 - k
            b = 0.0

        return r, g, b

    # ---------------------------------------------------------
    # カラーバー（青→赤）
    # ---------------------------------------------------------
    def create_colorbar(self, stamp):
        markers = []
        base_x = -3.0
        base_y = -3.0
        height = 1.8
        steps = 30

        for i in range(steps):
            t = i / (steps - 1)
            speed = self.v_min + t * (self.v_max - self.v_min)
            r, g, b = self.speed_to_color(speed)

            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = stamp
            m.ns = "legend"
            m.id = 700000 + i
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = base_x
            m.pose.position.y = base_y
            m.pose.position.z = t * height
            m.scale.x = 0.12
            m.scale.y = 0.12
            m.scale.z = height / steps
            m.color.r = r
            m.color.g = g
            m.color.b = b
            m.color.a = 1.0
            markers.append(m)

        # 上ラベル
        label_top = Marker()
        label_top.header.frame_id = self.frame_id
        label_top.header.stamp = stamp
        label_top.ns = "legend"
        label_top.id = 799998
        label_top.type = Marker.TEXT_VIEW_FACING
        label_top.action = Marker.ADD
        label_top.pose.position.x = base_x + 0.25
        label_top.pose.position.y = base_y
        label_top.pose.position.z = height + 0.05
        label_top.scale.z = 0.22
        label_top.color.r = 1.0
        label_top.color.g = 1.0
        label_top.color.b = 1.0
        label_top.color.a = 1.0
        label_top.text = f"{self.v_max:.1f} m/s"
        markers.append(label_top)

        # 下ラベル
        label_bottom = Marker()
        label_bottom.header.frame_id = self.frame_id
        label_bottom.header.stamp = stamp
        label_bottom.ns = "legend"
        label_bottom.id = 799999
        label_bottom.type = Marker.TEXT_VIEW_FACING
        label_bottom.action = Marker.ADD
        label_bottom.pose.position.x = base_x + 0.25
        label_bottom.pose.position.y = base_y
        label_bottom.pose.position.z = -0.05
        label_bottom.scale.z = 0.22
        label_bottom.color.r = 1.0
        label_bottom.color.g = 1.0
        label_bottom.color.b = 1.0
        label_bottom.color.a = 1.0
        label_bottom.text = f"{self.v_min:.1f} m/s"
        markers.append(label_bottom)

        return markers


def main(args=None):
    rclpy.init(args=args)
    node = TrackVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
