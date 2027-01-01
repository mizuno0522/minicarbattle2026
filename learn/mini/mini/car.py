"""画面の中の車。/cmd_vel のとおりに動き、場所 /odom と距離 /scan を流す。"""
import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

DT, RAYS = 0.02, 180


class Car(Node):
    def __init__(self):
        super().__init__('car')
        self.declare_parameter('scan_rate', 10.0)  # 1 秒に何回、距離を流すか
        self.declare_parameter('box', False)       # 道に箱を置く
        d = json.loads((Path(__file__).parent / 'course.json').read_text())
        self.walls, self.line = d['walls'], d['line']
        if self.get_parameter('box').value:
            x, y, q = 5.5, 1.1, 0.16
            self.walls += [[x - q, y - q, x + q, y - q], [x + q, y - q, x + q, y + q],
                           [x + q, y + q, x - q, y + q], [x - q, y + q, x - q, y - q]]
        (self.x, self.y), (x1, y1) = self.line[0], self.line[1]
        self.yaw = math.atan2(y1 - self.y, x1 - self.x)
        self.v = self.w = self.t = self.dist = self.lap_t = 0.0
        self.scan_t, self.touch, self.cmd, self.half = -9.0, False, Twist(), False
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_timer(DT, self.update)
        self.get_logger().info('started')

    def on_cmd(self, msg):
        self.cmd = msg

    def ray(self, a):
        """向き a の先で、いちばん近い壁までの距離"""
        dx, dy, best = math.cos(a), math.sin(a), 12.0
        for w in self.walls:
            ex, ey = w[2] - w[0], w[3] - w[1]
            q = dx * ey - dy * ex
            if abs(q) < 1e-9:
                continue
            t = ((w[0] - self.x) * ey - (w[1] - self.y) * ex) / q
            u = ((w[0] - self.x) * dy - (w[1] - self.y) * dx) / q
            if 0.0 < t < best and 0.0 <= u <= 1.0:
                best = t
        return best

    def near_wall(self, x, y):
        best = 9.0
        for w in self.walls:
            ex, ey = w[2] - w[0], w[3] - w[1]
            t = max(0.0, min(1.0, ((x - w[0]) * ex + (y - w[1]) * ey) / (ex * ex + ey * ey)))
            best = min(best, math.hypot(x - w[0] - ex * t, y - w[1] - ey * t))
        return best

    def update(self):
        self.t += DT
        if self.dist > 0.0:            # 合図を待っている間は数えない
            self.lap_t += DT
        want = self.cmd.linear.x
        curve = self.cmd.angular.z / want if abs(want) > 1e-3 else 0.0
        self.v += max(-4.0 * DT, min(2.5 * DT, want - self.v))      # 急には速くも遅くもなれない
        self.w = self.v * curve
        yaw = self.yaw + self.w * DT
        x, y = self.x + self.v * math.cos(yaw) * DT, self.y + self.v * math.sin(yaw) * DT
        hit = any(self.near_wall(x + math.cos(yaw) * o, y + math.sin(yaw) * o) < 0.1
                  for o in (0.12, -0.12))
        if hit and not self.touch and self.v > 0.3:
            self.get_logger().warn(f'当たりました x={x:.1f} y={y:.1f} 速さ {self.v:.1f} m/s')
        if hit:
            self.v = 0.0
        else:
            self.x, self.y, self.yaw = x, y, yaw
            self.dist += self.v * DT
        self.touch = hit
        d0 = math.hypot(self.x - self.line[0][0], self.y - self.line[0][1])
        self.half = self.half or d0 > 4.0
        if self.half and d0 < 0.3:
            self.get_logger().info(f'1 周 {self.lap_t:.1f} 秒')
            self.half, self.lap_t = False, 0.0
        now = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, 'odom', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z = math.sin(self.yaw / 2)
        o.pose.pose.orientation.w = math.cos(self.yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        self.pub_odom.publish(o)
        rate = max(0.05, self.get_parameter('scan_rate').value)
        if self.t - self.scan_t >= 1.0 / rate - 1e-6:
            self.scan_t = self.t
            s = LaserScan()
            s.header.stamp, s.header.frame_id = now, 'laser'
            s.angle_min, s.angle_increment = -math.pi, 2 * math.pi / RAYS
            s.angle_max = s.angle_min + (RAYS - 1) * s.angle_increment
            s.range_min, s.range_max = 0.05, 12.0
            s.ranges = [self.ray(self.yaw + s.angle_min + i * s.angle_increment) for i in range(RAYS)]
            self.pub_scan.publish(s)


def main():
    rclpy.init()
    try:
        rclpy.spin(Car())
    except KeyboardInterrupt:
        pass
