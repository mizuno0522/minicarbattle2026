#!/usr/bin/env python3
"""②坂道の開口 (地図では y 3.3 の仕切りの切れ目 x 5.95〜7.05) の実物の位置を、L2 から北へ向けた光線が y 3.3 を
どの x で「抜けた」か・「止まった」かで調べる (2026-10-15)。truth_*.npz の姿勢 (LiDAR を地図に当て直した値) を使う。
usage: gap_rays.py <bag ...>"""
import sys, os, glob, sqlite3, numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
H = '/home/jetson/ros_ws/scratchpad/realcar_run'
bins = np.arange(5.6, 8.41, 0.1); thru = np.zeros(len(bins) - 1); stop = np.zeros(len(bins) - 1)
for B in [a.rstrip('/') for a in sys.argv[1:]]:
    d = np.load(f'{H}/truth_{os.path.basename(B)}.npz'); T = d['t']; res = np.hypot(d['x'] - d['xs'], d['y'] - d['ys'])
    db = sqlite3.connect('file:' + glob.glob(B + '/*.db3')[0] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}; last = 0
    for ts, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/scan'],)):
        m = deserialize_message(data, LaserScan); t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; i = np.searchsorted(T, t)
        if i >= len(T) or abs(T[i] - t) > 0.02 or d['inl'][i] < 0.6 or res[i] > 0.05 or t - last < 0.1: continue
        px0, py0 = d['xs'][i], d['ys'][i]
        if not (1.95 < py0 < 3.0 and 5.0 < px0 < 9.0): continue      # L2 の中から
        last = t; r = np.asarray(m.ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment
        k = np.isfinite(r) & (r > 0.25) & (r < 8.0); th = d['yaw'][i] + a[k]; r = r[k]
        s = np.sin(th); up = s > 0.2                                     # 北向きの光線
        rc = (3.30 - py0) / np.where(up, s, 1)                           # y 3.30 を横切るまでの距離
        xc = px0 + rc * np.cos(th)
        ok = up & (rc > 0) & (rc < 4.0)
        h = ok & (r > rc + 0.10); st = ok & (np.abs(r - rc) <= 0.10)       # 抜けた / y 3.3 付近で止まった
        thru += np.histogram(xc[h], bins)[0]; stop += np.histogram(xc[st], bins)[0]
print(' x 区間      抜けた  止まった  抜けた割合')
for j in range(len(bins) - 1):
    n = thru[j] + stop[j]
    print(f'{bins[j]:4.1f}〜{bins[j+1]:4.1f} {int(thru[j]):7d} {int(stop[j]):8d}   {thru[j] / n if n else float("nan"):5.2f}')
