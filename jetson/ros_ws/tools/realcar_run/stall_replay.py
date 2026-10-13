#!/usr/bin/env python3
"""閉じた bag で「止まっているのに車輪は進んだと言う」の判定を机上で回す。usage: stall_replay.py <bag> [窓 s] [連続回数]"""
import sqlite3, glob, sys, numpy as np, math
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
import os; HW = float(os.environ.get('FS_HALF_WIDTH', '0.15'))      # 正面の帯の半幅 (0 で従来の扇だけ)
WIN = float(sys.argv[2]) if len(sys.argv) > 2 else 0.4; NREQ = int(sys.argv[3]) if len(sys.argv) > 3 else 2
db = sqlite3.connect('file:' + sorted(glob.glob(sys.argv[1] + '/*.db3'))[-1] + '?mode=ro', uri=True)
tp = {n: i for i, n in db.execute('select id,name from topics')}
ids = {tp['/scan']: 's', tp['/sensors/wheel_distance']: 'w', tp['/imu/yaw_rate']: 'g', tp['/fusion/odom']: 'o'}
def front_still(rp, rn, amin, inc, half=0.175, rmax=3.0):
    a = amin + np.arange(rp.size) * inc
    m = (np.abs(a) < half) & np.isfinite(rp) & np.isfinite(rn) & (rp > 0.05) & (rn > 0.05) & (rp < rmax) & (rn < rmax)
    if HW > 0: m &= np.abs(rp * np.sin(a)) < HW
    return (float(np.median(np.abs(rn[m] - rp[m]))), int(m.sum())) if m.sum() >= 10 else (float('nan'), int(m.sum()))
prev = None; t_prev = 0; ds = 0.0; dyaw = 0.0; tg = None; nst = 0; stalled = False; t0 = None; ev = []; pos = (0, 0, 0); run0 = None
for ts, tid, data in db.execute(f'select timestamp,topic_id,data from messages where topic_id in ({",".join(map(str, ids))}) order by timestamp'):
    t = ts / 1e9; k = ids[tid]
    if k == 'w': ds += abs(deserialize_message(data, Float32).data)
    elif k == 'g':
        w = deserialize_message(data, Float32).data
        if tg is not None: dyaw += w * (t - tg)
        tg = t
    elif k == 'o':
        m = deserialize_message(data, Odometry); pos = (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x)
    else:
        m = deserialize_message(data, LaserScan); r = np.asarray(m.ranges, float)
        if prev is None or prev.shape != r.shape: prev, t_prev, ds, dyaw = r, t, 0.0, 0.0; continue
        if t - t_prev < WIN: continue
        d, n = front_still(prev, r, m.angle_min, m.angle_increment)
        hit = ds >= 0.12 and abs(dyaw) <= 0.05 and n >= 10 and d < max(0.012, 0.12 * ds)
        nst = nst + 1 if hit else 0; was = stalled; stalled = nst >= NREQ
        if stalled != was: ev.append((t, stalled, ds, d, n, pos))
        prev, t_prev, ds, dyaw = r, t, 0.0, 0.0
T0 = ev[0][0] if ev else 0
tot = 0.0; last = None
for t, s, ds, d, n, p in ev:
    print(f'{t - T0:7.1f}s {"止まっている" if s else "解消      "} 車輪 {ds:.2f} m / 正面の変化 {d * 1000:.0f} mm ({n} 点) 融合 ({p[0]:.1f},{p[1]:.1f}) v{p[2]:.1f}')
    if s: last = t
    elif last is not None: tot += t - last; last = None
print(f'判定が立った回数 {sum(1 for e in ev if e[1])}、合計 {tot:.1f} s')
