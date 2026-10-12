import time, math, rclpy, numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from minicar_msgs.msg import FusionState, VehicleStatus
rclpy.init(); n = rclpy.create_node('standby_check'); d = {}; cnt = {}
def mk(k):
    def cb(m): d[k] = m; cnt[k] = cnt.get(k, 0) + 1
    return cb
n.create_subscription(LaserScan, '/scan', mk('scan'), qos_profile_sensor_data)
n.create_subscription(Odometry, '/fusion/odom', mk('odom'), 10)
n.create_subscription(FusionState, '/fusion/state', mk('fs'), 10)
n.create_subscription(VehicleStatus, '/vehicle_status', mk('vs'), 10)
n.create_subscription(String, '/active_controller', mk('ctrl'), 10)
T = 5.0; t0 = time.monotonic()
while time.monotonic() - t0 < T: rclpy.spin_once(n, timeout_sec=0.01)
print({k: round(v / T, 1) for k, v in cnt.items()})
if 'scan' in d:
    s = d['scan']; r = np.array(s.ranges); a = np.degrees(s.angle_min + np.arange(len(r)) * s.angle_increment); ok = np.isfinite(r) & (r > 0.03)
    for c in (-90, -60, -30, 0, 30, 60, 90):
        m = ok & (np.abs(a - c) < 2); print(f'  {c:+4d} 度: ' + (f'{np.median(r[m]):.2f} m' if m.any() else '無効'))
    print(f'  最短 {r[ok].min():.2f} m ({a[ok][r[ok].argmin()]:+.0f} 度)')
if 'odom' in d:
    p = d['odom'].pose.pose; q = p.orientation
    print(f'融合 ({p.position.x:.2f}, {p.position.y:.2f}) 向き {math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))):+.1f} 度 v {d["odom"].twist.twist.linear.x:+.2f}')
if 'fs' in d: print(d['fs'])
if 'vs' in d: v = d['vs']; print(f'armed={v.armed} failsafe={v.failsafe} steer={v.steer_pwm_us} thr={v.throttle_pwm_us} link={v.link_hz:.0f}Hz')
if 'ctrl' in d: print('controller:', d['ctrl'].data)
