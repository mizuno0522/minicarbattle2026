#!/usr/bin/env python3
"""外周の周ごと・区間ごとの時間と平均速度、出来事 (閉じた bag)。usage: sector_stat.py <bag> [<比べる bag>]"""
import sqlite3, glob, sys, numpy as np, math
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from rcl_interfaces.msg import Log
Z = [('L1 直線', lambda x, y: (y < 1.9) & (x >= 2.5) & (x < 8.0)), ('東の折り返し', lambda x, y: (x >= 8.0) & (y < 3.2)), ('L2 直線', lambda x, y: (y >= 1.9) & (y < 3.4) & (x >= 4.4) & (x < 8.0)),
     ('真ん中の U ターン', lambda x, y: (x < 4.4) & (x >= 1.75) & (y >= 1.9) & (y < 4.75)), ('L3 直線', lambda x, y: (y >= 3.4) & (y < 4.9) & (x >= 4.4) & (x < 8.4)), ('北東の角', lambda x, y: (x >= 8.4) & (y >= 3.2)),
     ('北の直線', lambda x, y: (y >= 4.9) & (x >= 1.5) & (x < 8.4)), ('西の外周', lambda x, y: (x < 1.75) | ((x < 2.5) & (y < 1.9)))]
def run(B):
    db = sqlite3.connect('file:' + sorted(glob.glob(B + '/*.db3'))[-1] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}
    def rd(name, typ, f): return np.array([(t / 1e9,) + tuple(f(deserialize_message(d, typ))) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
    o = rd('/fusion/odom', Odometry, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x)); lt = rd('/last_lap_time', Float32, lambda m: (m.data,))
    logs = [(t / 1e9, deserialize_message(d, Log).msg) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/rosout'],))]
    ends = []
    for t, v in lt:
        if v > 5 and (not ends or abs(v - ends[-1][1]) > 1e-3): ends.append((t, v))
    ends = ends[-3:]; s = ends[0][0] - ends[0][1]; bounds = [s] + [e[0] for e in ends]
    print(f'{B.rstrip("/").split("/")[-1]}  LAP ' + ' / '.join(f'{e[1]:.2f}' for e in ends))
    rows = {}
    for li in range(3):
        k = (o[:, 0] >= bounds[li]) & (o[:, 0] < bounds[li + 1]); t = o[k, 0]; x = o[k, 1]; y = o[k, 2]; v = o[k, 3]; dt = np.diff(t, append=t[-1]); used = np.zeros(len(t), bool)
        for nm, f in Z:
            m = f(x, y) & ~used; used |= m; rows.setdefault(nm, []).append((dt[m].sum(), np.sum(v[m] * dt[m]) / max(dt[m].sum(), 1e-6), np.percentile(v[m], 5) if m.sum() > 3 else float('nan')))
    for nm, _ in Z: print(f'  {nm:12s} ' + '   '.join(f'{r[0]:5.2f}s ({r[1]:.2f}, 最低 {r[2]:.2f})' for r in rows[nm]))
    for li in range(3):
        ev = [m[:46] for t, m in logs if bounds[li] <= t < bounds[li + 1] and any(q in m for q in ('再位置決め:', '向かってくる', 'スタック検出', '衝突検出', '正面の景色が動かない: 止'))]
        nd = sum(1 for t, m in logs if bounds[li] <= t < bounds[li + 1] and '疑わしい' in m)
        print(f'  {li + 1} 周目: 疑わしい {nd} 回' + (' | ' + ' | '.join(ev) if ev else ''))
    return o, bounds
for B in sys.argv[1:]: run(B)
