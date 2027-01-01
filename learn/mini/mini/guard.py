"""安全の係。走り方の命令 /drive_cmd を、前の距離を見て車へ渡す。"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class Guard(Node):
    def __init__(self):
        super().__init__('guard')
        self.declare_parameter('stop_distance', 0.3)   # 前がこの距離 [m] なら止まる
        self.run = False
        self.cmd, self.cmd_time = None, None
        # 一度も届かなければ、ずっと「前は空いている」と思いこむ。本当は、届かないときは止まるべき
        self.front = math.inf
        self.create_subscription(Bool, '/run', self.on_run, 10)
        self.create_subscription(Twist, '/drive_cmd', self.on_cmd, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.02, self.update)
        self.get_logger().info('started')

    def on_run(self, msg):
        self.run = msg.data

    def on_cmd(self, msg):
        self.cmd, self.cmd_time = msg, self.get_clock().now()

    def on_scan(self, msg):
        front = math.inf
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            x, y = r * math.cos(a), r * math.sin(a)
            if x > 0.0 and abs(y) < 0.10:          # 車の幅の中だけを見る
                front = min(front, x - 0.18)       # 0.18 = 車の前の端まで
        self.front = front

    def update(self):
        out = Twist()                              # 何も入れなければ「止まれ」
        fresh = self.cmd is not None and \
            (self.get_clock().now() - self.cmd_time).nanoseconds < 0.4e9
        if self.run and fresh:
            room = self.front - self.get_parameter('stop_distance').value
            limit = math.sqrt(max(0.0, 6.0 * room)) if math.isfinite(room) else math.inf
            v = self.cmd.linear.x
            out.linear.x = min(v, limit) if limit > 0.15 else 0.0
            # 遅くしても同じ道を通るように、回る速さも同じ割合で下げる
            out.angular.z = self.cmd.angular.z * (out.linear.x / v if v > 0.0 else 0.0)
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(Guard())
    except KeyboardInterrupt:
        pass
