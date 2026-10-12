#!/usr/bin/env python3
"""スタート位置 (L1、東向き、前は 3 m 以上開いている) で、/scan_raw に床の線が写っているかを見る。
前方 ±25 度の点の多くが 1 本の直線 (車から 1〜3.5 m) に乗っていれば床とみなし、線の式を出す。
usage: floor_check.py [--apply]   --apply で scan_floor_filter の enable / a / b を設定する"""
import sys, time, math, subprocess
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

rclpy.init(); n = rclpy.create_node('floor_check'); got = []
n.create_subscription(LaserScan, '/scan_raw', lambda m: got.append(m), qos_profile_sensor_data)
t = time.monotonic()
while len(got) < 12 and time.monotonic() - t < 5: rclpy.spin_once(n, timeout_sec=0.05)
if not got: print('★ /scan_raw が来ない'); sys.exit(2)
m = got[-1]; r = np.median(np.array([g.ranges for g in got], float), axis=0)
a = m.angle_min + np.arange(r.size) * m.angle_increment
k = np.isfinite(r) & (r > 0.06) & (np.abs(a) < math.radians(25))
x, y = r[k] * np.cos(a[k]), r[k] * np.sin(a[k])
front = np.median(r[np.isfinite(r) & (np.abs(a) < math.radians(5))]) if np.any(np.isfinite(r) & (np.abs(a) < math.radians(5))) else float('inf')
left = r[np.abs(a - math.pi / 2) < 0.05]; right = r[np.abs(a + math.pi / 2) < 0.05]
print(f'正面 {front:.2f} m / 左 {np.nanmedian(left):.2f} m / 右 {np.nanmedian(right):.2f} m / 前方 ±25 度の反射 {x.size} 点 (全 {int(np.sum(np.abs(a) < math.radians(25)))})')
floor = False; c = (0.0, 0.0)
if x.size > 60:
    best = 0
    rng = np.random.default_rng(0)
    for _ in range(200):                      # RANSAC: x = c1 + c0*y
        i, j = rng.choice(x.size, 2, replace=False)
        if abs(y[i] - y[j]) < 0.1: continue
        c0 = (x[i] - x[j]) / (y[i] - y[j]); c1 = x[i] - c0 * y[i]
        inl = np.abs(x - (c1 + c0 * y)) < 0.04
        if inl.sum() > best: best, c = inl.sum(), (c0, c1)
    frac = best / x.size
    print(f'直線 x = {c[1]:.2f} {c[0]:+.2f}*y に {frac*100:.0f}% の点が乗る')
    floor = frac > 0.6 and 0.8 < c[1] < 3.8 and abs(c[0]) < 1.2
print('判定: ' + ('★ 床が写っている (フィルタを入れる)' if floor else '床の線は見えない (フィルタなし)'))
if '--apply' in sys.argv:
    args = ['ros2', 'param', 'set', '/scan_floor_filter']
    if floor:
        subprocess.run(args + ['a', f'{c[1] - 0.10:.2f}'], capture_output=True)
        subprocess.run(args + ['b', f'{c[0]:.2f}'], capture_output=True)
    print(subprocess.run(args + ['enable', 'true' if floor else 'false'], capture_output=True, text=True).stdout.strip())
