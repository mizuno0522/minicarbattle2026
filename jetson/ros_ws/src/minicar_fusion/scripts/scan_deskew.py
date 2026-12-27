#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
回転の遅い LiDAR (RPLIDAR A1M8、約 7 Hz) の 1 周ぶんの歪みを直す。/scan_a1 → /scan (2026-12-27)。

1 周 (約 0.14 s) のあいだに車が動くので、点ごとに測った瞬間の車の位置が違う。ジャイロと融合の速さで、
全部の点を「1 周の終わり」の車から見た位置に移し、スタンプも 1 周の終わりにして出す。

点の時刻 (A1M8 + rplidar_ros 2.1.4 で 12/27 に実測):
  スタンプ = 1 周の始まり。上から見て時計回りに測り、ROS の角度 +180 度から −180 度へ減っていく。
"""
import collections
import math

import numpy as np


def deskew(ranges, angle_min, inc, scan_time, t0, hist, mount=(0.0, 0.0, 0.0), half_fov=math.pi, gap_m=0.15):
    """1 周ぶんの距離を、1 周の終わり (t0 + scan_time) から見た距離に直す。

    hist: (t, 速さ [m/s], ヨー角速度 [rad/s]) の時刻順の並び。mount: base_link から見た LiDAR の x, y, 向き。
    戻り値は ranges と同じ角度の並びの距離 (点の無い角度は inf)。
    """
    r = np.asarray(ranges, float)
    n = r.size
    th = angle_min + np.arange(n) * inc
    out = np.full(n, np.inf)
    ok = np.isfinite(r) & (r > 0.0)
    if not ok.any():
        return out
    t1 = t0 + scan_time
    tp = t0 + scan_time * np.clip((math.pi - th) / (2.0 * math.pi), 0.0, 1.0)
    # 細かい時刻の並びで車の動きを積み、終わりの姿勢から見た各時刻の姿勢を作る
    g = np.linspace(t0, t1, 41)
    if hist:
        h = np.asarray(hist, float)
        v, w = np.interp(g, h[:, 0], h[:, 1]), np.interp(g, h[:, 0], h[:, 2])
    else:
        v = w = np.zeros(g.size)
    dt = np.diff(g)
    yaw = np.r_[0.0, np.cumsum(0.5 * (w[1:] + w[:-1]) * dt)]
    ym, vm = 0.5 * (yaw[1:] + yaw[:-1]), 0.5 * (v[1:] + v[:-1])
    x, y = np.r_[0.0, np.cumsum(vm * np.cos(ym) * dt)], np.r_[0.0, np.cumsum(vm * np.sin(ym) * dt)]
    c, s = math.cos(yaw[-1]), math.sin(yaw[-1])
    ex, ey, eyaw = x - x[-1], y - y[-1], yaw - yaw[-1]
    ex, ey = c * ex + s * ey, -s * ex + c * ey
    px, py, pt = (np.interp(tp[ok], g, q) for q in (ex, ey, eyaw))
    mx, my, mt = mount
    # LiDAR の点 → その瞬間の base_link → 終わりの base_link → 終わりの LiDAR
    bx, by = mx + r[ok] * np.cos(th[ok] + mt), my + r[ok] * np.sin(th[ok] + mt)
    qx = px + bx * np.cos(pt) - by * np.sin(pt) - mx
    qy = py + bx * np.sin(pt) + by * np.cos(pt) - my
    rq, aq = np.hypot(qx, qy), np.arctan2(qy, qx) - mt
    aq = (aq - angle_min + math.pi / n) % (2.0 * math.pi) + angle_min - math.pi / n
    i = np.rint((aq - angle_min) / inc).astype(int)
    k = (i >= 0) & (i < n)
    np.minimum.at(out, i[k], rq[k])
    # 移したことで空いた 1〜2 本分は、両隣が同じ面のときだけ埋める
    f = np.isfinite(out)
    idx = np.flatnonzero(f)
    if idx.size > 1:
        a, b = idx[:-1], idx[1:]
        for w_ in (2, 3):
            m = (b - a == w_) & (np.abs(out[b] - out[a]) < gap_m)
            for j in range(1, w_):
                out[a[m] + j] = out[a[m]] + (out[b[m]] - out[a[m]]) * j / w_
    out[np.abs(th) > half_fov] = np.inf
    return out


def main():
    import rclpy
    import minicar_common.rclpy_lean  # noqa: F401  起こされる手間を減らす (読み込むだけで効く)
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32

    class ScanDeskew(Node):
        def __init__(self):
            super().__init__('scan_deskew')
            d = lambda k, v: self.declare_parameter(k, v).value
            self.enable = bool(d('enable', True))          # false = 歪みはそのまま。スタンプと画角だけ直す
            self.half = math.radians(float(d('fov_deg', 190.0))) / 2.0   # 自車の写り込みを避ける (UST のときと同じ ±95 度)
            self.mount = tuple(float(d(k, 0.0)) for k in ('lidar_mount_x_m', 'lidar_mount_y_m', 'lidar_mount_yaw_rad'))
            self.v = 0.0
            self.hist = collections.deque(maxlen=200)
            self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan_a1', self.cb_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/fusion/odom', self.cb_odom, 20)
            self.create_subscription(Float32, '/imu/yaw_rate', self.cb_gyro, 20)

        def cb_odom(self, m):
            self.v = m.twist.twist.linear.x

        def cb_gyro(self, m):
            self.hist.append((self.get_clock().now().nanoseconds * 1e-9, self.v, m.data))

        def cb_scan(self, m):
            t0 = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            now = self.get_clock().now().nanoseconds * 1e-9
            T = min(max(m.scan_time, 0.0), 0.3)
            if self.enable:
                h = [q for q in self.hist if q[0] > t0 - 0.1]
                r = deskew(m.ranges, m.angle_min, m.angle_increment, T, t0, h, self.mount, self.half)
            else:
                r = np.asarray(m.ranges, float)
                r[np.abs(m.angle_min + np.arange(r.size) * m.angle_increment) > self.half] = np.inf
            m.ranges = r.astype(np.float32).tolist()
            m.intensities = []
            m.time_increment = 0.0                         # 全部の点が同じ時刻になった
            m.header.stamp = Time(nanoseconds=int(min(t0 + T, now) * 1e9)).to_msg()
            self.pub.publish(m)

    rclpy.init()
    n = ScanDeskew()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
