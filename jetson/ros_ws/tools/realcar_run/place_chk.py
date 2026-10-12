import time, math, numpy as np, rclpy, sys
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('place_chk'); S = []
n.create_subscription(LaserScan, '/scan', lambda m: S.append(m), qos_profile_sensor_data)
t = time.monotonic()
while time.monotonic() - t < 1.0: rclpy.spin_once(n, timeout_sec=0.02)
m = S[-1]; r = np.asarray(m.ranges, float); a = np.degrees(m.angle_min + np.arange(r.size) * m.angle_increment); ok = np.isfinite(r) & (r > 0.03) & (r < 30)
def med(c, w=4):
    k = ok & (np.abs(a - c) < w); return float(np.median(r[k])) if k.sum() > 3 else float('nan')
f, R, L = med(0, 6), med(-90), med(90); good = (not f < 5.0) and 0.8 < R < 1.6 and 0.4 < L < 1.1
print(f'正面 {f:.2f} 右 {R:.2f} 左 {L:.2f} →', 'OK' if good else 'P1 ではない'); sys.exit(0 if good else 1)
