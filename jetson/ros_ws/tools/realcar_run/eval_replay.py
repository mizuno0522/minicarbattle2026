#!/usr/bin/env python3
"""机上再生した融合の姿勢 (replay_fusion2.sh の出力) を、LiDAR から出した本当の姿勢と区間ごとに比べる。
usage: eval_replay.py <truth.npz> <再生の出力 ...> [--rec <元の bag>]   誤差は 進行方向 (+ は先行) / 横方向 の 中央 と |誤差| の 90% 点"""
import sys, glob, math, sqlite3, numpy as np
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
a = [x for x in sys.argv[1:] if x != '--rec']; d = np.load(a[0]); T, x, y, yaw, v = d['t'], d['xs'], d['ys'], d['yaw'], d['v']
ok = np.isfinite(v) & (np.hypot(d['x'] - d['xs'], d['y'] - d['ys']) < 0.08) & (d['inl'] >= 0.5)
Z = [('L1', (y < 1.9) & (x >= 2.5) & (x < 8.0)), ('東 入口', (x >= 8.0) & (y < 1.9)), ('東 出口', (x >= 8.0) & (y >= 1.9) & (y < 3.2)), ('L2 前半', (y >= 1.9) & (y < 3.4) & (x >= 6.2) & (x < 8.0)), ('L2 後半', (y >= 1.9) & (y < 3.4) & (x >= 4.4) & (x < 6.2)),
     ('真ん中の U', (x < 4.4) & (x >= 1.75) & (y >= 1.9) & (y < 4.75)), ('L3', (y >= 3.4) & (y < 4.9) & (x >= 4.4) & (x < 8.4)), ('北東の角', (x >= 8.4) & (y >= 3.2)), ('北の直線', (y >= 4.9) & (x >= 1.5) & (x < 8.4)), ('西の外周', (x < 1.75) | ((x < 2.5) & (y < 1.9))), ('全体', x > -9)]
def fus(B):
    db = sqlite3.connect('file:' + sorted(glob.glob(B.rstrip('/') + '/*.db3'))[-1] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}
    o = np.array([(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x) for m in (deserialize_message(r, Odometry) for (r,) in db.execute('select data from messages where topic_id=? order by timestamp', (tp['/fusion/odom'],)))])
    nd = 0; last = False
    for (r,) in db.execute('select data from messages where topic_id=? order by timestamp', (tp['/fusion/loc_doubt'],)):
        b = deserialize_message(r, Bool).data; nd += int(b and not last); last = b
    return o, nd
print(f'{"":12s}' + ''.join(f'{n[0]:>20s}' for n in Z))
for B in a[1:]:
    o, nd = fus(B); m = ok & (T > o[0, 0]) & (T < o[-1, 0]); ex = np.interp(T, o[:, 0], o[:, 1]) - x; ey = np.interp(T, o[:, 0], o[:, 2]) - y
    al = ex * np.cos(yaw) + ey * np.sin(yaw); la = -ex * np.sin(yaw) + ey * np.cos(yaw); dt = np.diff(T, prepend=T[0]); dt[dt > 0.2] = 0
    row = ''.join((f'  {np.median(al[m & k]):+.2f}/{np.median(la[m & k]):+.2f} {np.percentile(np.hypot(al, la)[m & k], 90):.2f}  ' if (m & k).sum() > 5 else f'{"-":>20s}') for _, k in Z)
    print(f'{B.rstrip("/").split("/")[-1][-12:]:12s}{row} | 距離 融合/本当 {np.sum(np.interp(T, o[:, 0], o[:, 3])[m] * dt[m]) / np.sum(v[m] * dt[m]):.2f}  疑わしい {nd} 回')
