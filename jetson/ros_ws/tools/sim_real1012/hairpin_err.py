#!/usr/bin/env python3
"""sim の bag で、東の折り返し (トンネル) の通過ごとの 融合 - 真値 の位置の差を出す。usage: hairpin_err.py <bag_dir> ..."""
import sys, glob, math, sqlite3, numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
for B in sys.argv[1:]:
    db = sqlite3.connect(glob.glob(B + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    def rd(name): return np.array([(t / 1e9, m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x) for t, m in ((t, deserialize_message(d, Odometry)) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],)))])
    o = rd('/sim/odom_truth'); f = rd('/fusion/odom'); t, x, y, v = o.T
    ex = np.interp(t, f[:, 0], f[:, 1]) - x; ey = np.interp(t, f[:, 0], f[:, 2]) - y; vf = np.interp(t, f[:, 0], f[:, 3]); dt = np.diff(t, prepend=t[0])
    idx = np.where((x >= 8.0) & (y < 3.2) & (v > 0.2))[0]; R = []
    for g in np.split(idx, np.where(np.diff(idx) > 8)[0] + 1):
        if len(g) < 25 or y[g[0]] > 1.9 or y[g[-1]] < 1.9: continue
        j = np.where((t > t[g[-1]]) & (x <= 7.0))[0]; j = j[0] if len(j) and t[j[0]] - t[g[-1]] < 1.5 else g[-1]
        T = t[g[-1]] - t[g[0]]; R.append((ex[g[0]], ey[g[0]], ex[g[-1]], ey[g[-1]], ex[j], ey[j], np.sum(v[g] * dt[g]) / T, np.sum(vf[g] * dt[g]) / T, np.sum((vf[g] - v[g]) * dt[g])))
    R = np.array(R); m = np.median(R, 0)
    print(f'{B}: 通過 {len(R)} 回。入口 ({m[0]:+.2f},{m[1]:+.2f}) 出口 x=8 ({m[2]:+.2f},{m[3]:+.2f}) L2 x=7 ({m[4]:+.2f},{m[5]:+.2f}) | 速度 真値 {m[6]:.2f} / 融合 {m[7]:.2f}、距離の過大 {m[8]:+.2f} m (北の差の最大 {R[:, 5].max():+.2f})')
