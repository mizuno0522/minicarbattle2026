#!/usr/bin/env python3
"""直線を後退してスタート位置へ戻す (較正の走行の後始末)。正面の壁までの距離が --front に達したら止まる。
後ろは見えない (LiDAR ±95 度) ので、いま前進してきた直線でだけ使う。向きはジャイロの積分で保つ。
usage: back_to_start.py --front 7.5 [--throttle -0.20] [--max-time 15]   (cmd_arbiter は止めておく)"""
import argparse, math, time
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand
ap = argparse.ArgumentParser(); ap.add_argument('--front', type=float, required=True)
ap.add_argument('--throttle', type=float, default=-0.20); ap.add_argument('--max-time', type=float, default=15.0)
a = ap.parse_args()
rclpy.init(); n = rclpy.create_node('back_to_start'); st = dict(front=None, side=9.9, wz=0.0, t_scan=0.0)
def cb(m):
    r = np.asarray(m.ranges, float); ang = m.angle_min + np.arange(r.size) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.03) & (r < 30.0); k = ok & (np.abs(ang) < math.radians(3))   # 65.53 m は反射なし
    if k.any(): st['front'] = float(np.median(r[k]))
    s = ok & (np.abs(np.abs(ang) - math.pi / 2) < math.radians(20))
    st['side'] = float(np.min(r[s])) if s.any() else 9.9; st['t_scan'] = time.monotonic()
n.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
n.create_subscription(Float32, '/imu/yaw_rate', lambda m: st.update(wz=m.data), 20)
pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10)
def send(thr, steer):
    m = DriveCommand(); m.source = 'back_to_start'; m.use_raw_throttle = True
    m.throttle_norm = float(thr); m.steer_norm = float(steer); pub.publish(m)
t = time.monotonic()
while st['front'] is None and time.monotonic() - t < 3: rclpy.spin_once(n, timeout_sec=0.05)
if st['front'] is None: print('★ /scan が来ない'); raise SystemExit(2)
f0 = st['front']; print(f'開始: 正面 {f0:.2f} m → 目標 {a.front:.2f} m (後退 {a.front - f0:.2f} m)', flush=True)
yaw = 0.0; why = '時間切れ'; t0 = tp = time.monotonic()
try:
    while time.monotonic() - t0 < a.max_time:
        rclpy.spin_once(n, timeout_sec=0.02); now = time.monotonic(); yaw += st['wz'] * (now - tp); tp = now
        if st['front'] >= a.front: why = '目標の距離に達した'; break
        if st['side'] < 0.15: why = f'横が近い ({st["side"]:.2f} m)'; break
        if now - st['t_scan'] > 0.5: why = 'スキャンが途絶えた'; break
        send(a.throttle, max(-0.3, min(0.3, 1.5 * yaw)))     # 後退では舵の効きが逆 (向きが左へずれたら左へ切る)
finally:
    for _ in range(40): send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)
t1 = time.monotonic()
while time.monotonic() - t1 < 1.5: rclpy.spin_once(n, timeout_sec=0.05)
print(f'停止: {why}。{t1 - t0:.1f} 秒、正面 {st["front"]:.2f} m、横 {st["side"]:.2f} m、向きのずれ {math.degrees(yaw):+.1f} 度')
