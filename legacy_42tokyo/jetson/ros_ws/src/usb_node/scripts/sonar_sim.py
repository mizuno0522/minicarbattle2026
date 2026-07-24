#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import random
from collections import deque

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Range

import tf2_ros

class MultiSonarNode(Node):
    def __init__(self):
        super().__init__('multi_sonar_node')

        # -----------------------------
        # パラメータ
        # -----------------------------
        self.declare_parameter('noise_base', 0.01)
        self.declare_parameter('noise_k', 0.02)
        self.declare_parameter('delay_mean', 0.05)
        self.declare_parameter('delay_jitter', 0.02)
        self.declare_parameter('alpha', 0.5)

        self.noise_base = self.get_parameter('noise_base').value
        self.noise_k = self.get_parameter('noise_k').value
        self.delay_mean = self.get_parameter('delay_mean').value
        self.delay_jitter = self.get_parameter('delay_jitter').value
        self.alpha = self.get_parameter('alpha').value

        # 遅延キューとフィルタ状態
        self.delay_queue = deque()
        self.filtered_values = {
            "front_left": None, "front_center": None, "front_right": None,
            "side_left": None, "side_right": None,
        }

        # -----------------------------
        # TF バッファとリスナー
        # -----------------------------
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # -----------------------------
        # 購読・配信
        # -----------------------------
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, 10)
        
        self.channel_names = ["front_center", "front_left", "front_right", "side_left", "side_right"]
        self.pub_map = {
            name: self.create_publisher(Range, f'/sonar/{name}', 10)
            for name in self.channel_names
        }

        # -----------------------------
        # タイマー設定
        # -----------------------------
        # 1. センサー計算タイマー (5Hz)
        self.create_timer(0.2, self.update_sonar)
        # 2. 遅延キュー監視タイマー (50Hz)
        self.create_timer(0.02, self.update_delay_queue)

        self.map: OccupancyGrid | None = None

    def map_callback(self, msg: OccupancyGrid):
        self.map = msg

    def update_sonar(self):
        if self.map is None:
            return

        # map -> base_link の変換を取得
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(nanoseconds=0)
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().warn(f"TF transformation failed: {e}", throttle_duration_sec=2.0)
            return

        px = tf.transform.translation.x
        py = tf.transform.translation.y

        # クォータニオンから Yaw を算出
        q = tf.transform.rotation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        self.calculate_and_enqueue_ranges(px, py, yaw)

    def calculate_and_enqueue_ranges(self, px, py, yaw):
        sensor_angles = {
            "front_center": yaw,
            "front_left": yaw + math.radians(45),
            "front_right": yaw - math.radians(45),
            "side_left": yaw + math.radians(90),
            "side_right": yaw - math.radians(90),
        }

        for name, angle in sensor_angles.items():
            dist = self.raycast(px, py, angle)
            # raycast は 0.0〜2.0[m] を返す想定
            if math.isnan(dist) or math.isinf(dist):
                dist = 2.0

            noisy = self.apply_noise(dist)
            filtered = self.apply_filter(name, noisy)
            self.enqueue_delayed_publish(name, filtered)

    def apply_noise(self, dist: float) -> float:
        """距離に応じたノイズを加えるが、0.0〜2.0[m] の範囲は保つ"""
        sigma = self.noise_base + self.noise_k * dist
        noisy = dist + random.gauss(0.0, sigma)
        # ★ ここを修正：0.05 ではなく 0.0 を下限にする
        noisy = max(0.0, min(2.0, noisy))
        return noisy

    def apply_filter(self, name: str, value: float) -> float:
        prev = self.filtered_values[name]
        if prev is None:
            self.filtered_values[name] = value
            return value
        filtered = self.alpha * value + (1 - self.alpha) * prev
        self.filtered_values[name] = filtered
        return filtered

    def enqueue_delayed_publish(self, name: str, dist: float):
        msg = Range()
        msg.header.frame_id = f"sensor_{name}"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = math.radians(30.0)
        # ★ ここも修正：0.0 を許容する（コース外＝0m を表現するため）
        msg.min_range = 0.0
        msg.max_range = 2.0
        msg.range = dist

        delay = self.delay_mean + random.uniform(-self.delay_jitter, self.delay_jitter)
        publish_time_ns = self.get_clock().now().nanoseconds + int(delay * 1e9)
        self.delay_queue.append((publish_time_ns, self.pub_map[name], msg))

    def update_delay_queue(self):
        now_ns = self.get_clock().now().nanoseconds
        while self.delay_queue:
            pub_time, pub, msg = self.delay_queue[0]
            if now_ns >= pub_time:
                pub.publish(msg)
                self.delay_queue.popleft()
            else:
                break

    def raycast(self, px: float, py: float, angle: float) -> float:
        if self.map is None:
            return 2.0

        res = self.map.info.resolution
        ox = self.map.info.origin.position.x
        oy = self.map.info.origin.position.y
        width = self.map.info.width
        height = self.map.info.height
        data = self.map.data

        max_range = 2.0
        step = res / 2.0 
        steps = int(max_range / step)

        for i in range(steps):
            r = i * step
            tx = px + r * math.cos(angle)
            ty = py + r * math.sin(angle)

            gx = int((tx - ox) / res)
            gy = int((ty - oy) / res)

            # ★ ここを修正：「マップ外に出たら 0.0m（=コース外）」にする
            if gx < 0 or gy < 0 or gx >= width or gy >= height:
                return 0.0

            idx = gy * width + gx
            if data[idx] >= 65:  # 壁判定
                return r

        # マップ内に障害物が無ければ最大レンジ
        return max_range

def main(args=None):
    rclpy.init(args=args)
    node = MultiSonarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
