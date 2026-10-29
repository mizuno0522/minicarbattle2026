"""LiDAR の取付の確認 (車を P1 に止めて、スタックは arm 済み): 2 秒ぶんのスキャンを地図に当て、向き・位置・壁に乗る点の
割合を出し、今日の P1 発進時 (truth_2026*.npz の最初の点) と比べる。usage: mount_chk.py"""
import sys, time, math, glob, numpy as np, rclpy
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/realcar_run')
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from scan_truth import icp
from course import default_course

rclpy.init(); n = rclpy.create_node('mount_chk'); S = []
n.create_subscription(LaserScan, '/scan', lambda m: S.append(m), qos_profile_sensor_data)
t = time.monotonic()
while time.monotonic() - t < 2.0: rclpy.spin_once(n, timeout_sec=0.02)
if not S: sys.exit('★ /scan が来ていない')
W = np.asarray(default_course(use_shortcut=False, narrow_divider=True).wall_segments(), float)
res = []
for m in S[::4]:
    r = np.asarray(m.ranges, float); a = m.angle_min + m.angle_increment * np.arange(r.size)
    k = np.isfinite(r) & (r > 0.25) & (r < 9.0)
    pts = np.stack([r[k] * np.cos(a[k]), r[k] * np.sin(a[k])], 1)[::3]
    res.append(icp(pts, W, 2.50, 1.21, 0.0))
R = np.array(res)
x, y, th, inl, rms = np.median(R, 0)
print(f'今: スキャン {len(R)} 本  位置 ({x:.3f}, {y:.3f})  向き {math.degrees(th):+.1f} 度  壁に乗る点 {inl * 100:.0f}%  rms {rms * 100:.1f} cm')
print('今日の P1 発進時:')
for f in sorted(glob.glob('/home/jetson/ros_ws/scratchpad/realcar_run/truth_*.npz')):
    d = np.load(f)
    if not f.split('/')[-1].startswith(('truth_20261029', 'truth_last')): continue
    i = slice(0, 5)
    if abs(np.median(d['x'][i]) - 2.45) > 0.3: continue
    print(f"  {f.split('/')[-1]:32s} ({np.median(d['x'][i]):.3f}, {np.median(d['y'][i]):.3f})  向き {math.degrees(np.median(d['yaw'][i])):+.1f} 度  "
          f"壁に乗る点 {np.median(d['inl'][i]) * 100:.0f}%  rms {np.median(d['rms'][i]) * 100:.1f} cm")
