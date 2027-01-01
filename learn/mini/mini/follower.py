"""走り方を決める係。いまの場所 /odom を見て、線の少し先へ向かう命令を出す。"""
import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Follower(Node):
    def __init__(self):
        super().__init__('follower')
        self.declare_parameter('speed', 1.2)       # 最高速 [m/s]
        self.line = json.loads((Path(__file__).parent / 'course.json').read_text())['line']
        self.pub = self.create_publisher(Twist, '/drive_cmd', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.get_logger().info('started')

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        n = len(self.line)
        i = min(range(n), key=lambda k: math.hypot(self.line[k][0] - p.x, self.line[k][1] - p.y))
        look = 0.5 + 0.12 * msg.twist.twist.linear.x    # 速いほど遠くを見る
        while math.hypot(self.line[i][0] - p.x, self.line[i][1] - p.y) < look:
            i = (i + 1) % n
        dx, dy = self.line[i][0] - p.x, self.line[i][1] - p.y
        angle = math.atan2(dy, dx) - yaw
        curve = 2.0 * math.sin(angle) / math.hypot(dx, dy)          # 曲がりのきつさ [1/m]
        curve = max(-1.98, min(1.98, curve))                        # ハンドルの限界
        v = min(self.get_parameter('speed').value, math.sqrt(4.0 / max(abs(curve), 1e-3)))
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, v * curve                  # 左回りがプラス
        self.pub.publish(cmd)


def main():
    rclpy.init()
    try:
        rclpy.spin(Follower())
    except KeyboardInterrupt:
        pass
