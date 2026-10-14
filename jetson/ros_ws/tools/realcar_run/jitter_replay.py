#!/usr/bin/env python3
"""直線での融合の姿勢の揺れ (本当の姿勢との差の振れ幅): 横の差 [m] と向きの差 [度] の、通過ごとの最大−最小の中央。
制御が追いかける「見かけの揺れ」の大きさ。usage: jitter_replay.py <truth.npz> <再生の出力...>"""
import sys, glob, math, sqlite3, numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
d = np.load(sys.argv[1]); T, x, y, yaw, v = d['t'], d['xs'], d['ys'], d['yaw'], d['v']
ok = np.isfinite(v) & (v > 0.3) & (np.hypot(d['x'] - d['xs'], d['y'] - d['ys']) < 0.08) & (d['inl'] >= 0.5)
BOX = dict(L2=(3.8, 1.9, 7.0, 3.3, math.pi), N=(2.6, 5.4, 8.0, 6.1, math.pi), L1=(2.4, 0.5, 7.0, 1.9, 0.0), L3=(3.8, 3.3, 7.6, 4.7, 0.0))
for B in sys.argv[2:]:
    db = sqlite3.connect('file:' + sorted(glob.glob(B.rstrip('/') + '/*.db3'))[-1] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}
    o = np.array([(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))
                  for m in (deserialize_message(r, Odometry) for (r,) in db.execute('select data from messages where topic_id=? order by timestamp', (tp['/fusion/odom'],)))])
    m0 = ok & (T > o[0, 0]) & (T < o[-1, 0])
    fx, fy = np.interp(T, o[:, 0], o[:, 1]), np.interp(T, o[:, 0], o[:, 2])
    fyaw = np.interp(T, o[:, 0], np.unwrap(o[:, 3]))
    out = []
    for nm, (x0, y0, x1, y1, h) in BOX.items():
        m = m0 & (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1) & (np.abs(np.angle(np.exp(1j * (yaw - h)))) < 0.8)
        idx = np.where(m)[0]
        if len(idx) < 5:
            continue
        lat, hd = [], []
        for r in np.split(idx, np.where(np.diff(idx) > 3)[0] + 1):
            if len(r) < 5:
                continue
            la = -(fx[r] - x[r]) * np.sin(yaw[r]) + (fy[r] - y[r]) * np.cos(yaw[r])
            dh = np.degrees(np.angle(np.exp(1j * (fyaw[r] - yaw[r]))))
            lat.append(np.ptp(la)); hd.append(np.ptp(dh))
        out.append(f'{nm} 横 {np.median(lat):.2f} m 向き {np.median(hd):4.1f}°')
    print(B.rstrip('/').split('/')[-1].ljust(8), ' | '.join(out))
