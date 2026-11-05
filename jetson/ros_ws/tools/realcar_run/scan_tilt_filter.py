#!/usr/bin/env python3
"""/scan_raw → /scan。LiDAR の走査面の傾き (台は輪ゴム留めで前下がり) から、「その距離ではビームが壁の帯より下を通るので
壁ではありえない」点を捨てる (2026-11-04)。

ビームの高さ z(d, θ) = h − d·tan(pitch·cosθ − roll·sinθ)。z < wall_base (板の下端 30 mm) になる距離より先の点は、
床か壁の下のすき間の向こうなので inf にする。走行中の揺れやブレーキで傾きが増えたぶんの床は残る (切りすぎて本物の壁を
捨てないため、静止の傾きだけを使う)。
パラメータ: enable / height_m / wall_base_m / pitch_deg (前下がりが +) / roll_deg (右下がりが +) / margin_m (帯の下端からの余裕、
+ で多めに残す)。走行中に ros2 param set で変えられる。
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class TiltFilter(Node):
    def __init__(self):
        super().__init__('scan_tilt_filter')
        for k, v in (('enable', True), ('height_m', 0.08), ('wall_base_m', 0.03), ('pitch_deg', 0.93),
                     ('roll_deg', 0.5), ('margin_m', 0.0)):
            self.declare_parameter(k, v)
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_raw', self.cb, qos_profile_sensor_data)
        self.key = None
        self.n_in = self.n_cut = 0
        self.create_timer(10.0, self.report)

    def _cut(self, m, n):
        g = lambda k: self.get_parameter(k).value
        key = (n, m.angle_min, m.angle_increment, g('height_m'), g('wall_base_m'), g('pitch_deg'), g('roll_deg'), g('margin_m'))
        if key != self.key:
            th = m.angle_min + np.arange(n) * m.angle_increment
            slope = np.tan(math.radians(g('pitch_deg')) * np.cos(th) - math.radians(g('roll_deg')) * np.sin(th))
            drop = g('height_m') - g('wall_base_m') + g('margin_m')
            with np.errstate(divide='ignore'):
                self.d_cut = np.where(slope > 1e-6, drop / slope, np.inf).astype(np.float32)
            self.key = key
            k = np.abs(th) < 0.05
            self.get_logger().info(f'壁ではありえない距離: 正面 {float(np.min(self.d_cut[k])):.2f} m より先を捨てる')
        return self.d_cut

    def cb(self, m):
        if self.get_parameter('enable').value:
            r = np.asarray(m.ranges, dtype=np.float32)
            cut = self._cut(m, r.size)
            far = np.isfinite(r) & (r > cut)
            self.n_in += int(np.isfinite(r).sum()); self.n_cut += int(far.sum())
            r[far] = math.inf
            m.ranges = r.tolist()
        self.pub.publish(m)

    def report(self):
        if self.n_in:
            self.get_logger().info(f'捨てた点 {self.n_cut / self.n_in * 100:.1f}%')
        self.n_in = self.n_cut = 0


def main():
    rclpy.init()
    rclpy.spin(TiltFilter())


if __name__ == '__main__':
    main()
