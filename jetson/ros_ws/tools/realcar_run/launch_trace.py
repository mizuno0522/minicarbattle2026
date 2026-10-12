#!/usr/bin/env python3
"""発進から数秒の スロットル・舵・ヨーレート・融合の位置 (閉じた bag を渡す)。usage: launch_trace.py <bag> [秒]"""
import sqlite3, glob, sys, numpy as np, math
from rclpy.serialization import deserialize_message
from minicar_msgs.msg import DriveCommand
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
db = sqlite3.connect('file:' + sorted(glob.glob(sys.argv[1] + '/*.db3'))[-1] + '?mode=ro', uri=True)
tp = {n: i for i, n in db.execute('select id,name from topics')}
def rd(name, typ, f): return np.array([(t / 1e9,) + tuple(f(deserialize_message(d, typ))) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
a = rd('/actuator_cmd', DriveCommand, lambda m: (m.throttle_norm, m.steer_norm))
w = rd('/imu/yaw_rate', Float32, lambda m: (m.data,))
o = rd('/fusion/odom', Odometry, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)))
on = np.where((a[1:, 1] > 0.05) & (a[:-1, 1] <= 0.05))[0]; t0 = a[on[-1] + 1, 0] if len(on) else a[0, 0]
# 最後の発進 (スロットルが 3 秒以上 0 だった後の立ち上がり)
for i in on[::-1]:
    if i < 5 or a[i, 0] - a[max(0, i - 60), 0] > 0 and np.all(np.abs(a[max(0, i - 60):i, 1]) < 0.02): t0 = a[i + 1, 0]; break
dur = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
print('  t    thr  steer  ヨーレート[度/s]  融合 x,y      v   向き[度]')
for t in np.arange(t0 - 0.2, t0 + dur, 0.15):
    i = min(np.searchsorted(a[:, 0], t), len(a) - 1); j = min(np.searchsorted(w[:, 0], t), len(w) - 1); k = min(np.searchsorted(o[:, 0], t), len(o) - 1)
    print(f'{t - t0:5.2f} {a[i, 1]:+.2f} {a[i, 2]:+.2f}   {math.degrees(w[j, 1]):+7.1f}      ({o[k, 1]:.2f},{o[k, 2]:+.2f}) {o[k, 3]:+.2f} {math.degrees(o[k, 4]):+6.1f}')
