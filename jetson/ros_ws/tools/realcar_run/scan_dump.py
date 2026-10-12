import sys, time, math, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('scan_dump'); got = []
n.create_subscription(LaserScan, '/scan', lambda m: got.append(m), qos_profile_sensor_data)
t = time.monotonic()
while len(got) < 20 and time.monotonic() - t < 12: rclpy.spin_once(n, timeout_sec=0.1)
if not got: print('scan なし'); sys.exit(1)
m = got[-1]; r = np.median(np.array([g.ranges for g in got], float), axis=0)
a = m.angle_min + np.arange(r.size) * m.angle_increment
print(f'点数 {r.size} 角度 {math.degrees(a[0]):.0f}..{math.degrees(a[-1]):.0f} 度')
for d in range(-90, 91, 10):
    k = np.abs(a - math.radians(d)) < math.radians(2)
    v = r[k]; v = v[np.isfinite(v) & (v > 0.05)]
    print(f'{d:+4d} 度: ' + (f'{np.median(v):5.2f} m  (x {np.median(v)*math.cos(math.radians(d)):+.2f}, y {np.median(v)*math.sin(math.radians(d)):+.2f})' if v.size else '反射なし'))
ok = np.isfinite(r) & (r > 0.05) & (np.abs(a) < math.radians(60))
x = r[ok]*np.cos(a[ok]); y = r[ok]*np.sin(a[ok])
if x.size > 50:
    A = np.c_[y, np.ones_like(y)]; c, res, *_ = np.linalg.lstsq(A, x, rcond=None)
    e = x - A @ c
    print(f'前方 ±60 度の点を直線 x = {c[1]:.2f} {c[0]:+.2f}*y に当てはめ: 残差の中央値 {np.median(np.abs(e)):.3f} m ({x.size} 点)')
np.save(sys.argv[1], np.c_[a, r])
