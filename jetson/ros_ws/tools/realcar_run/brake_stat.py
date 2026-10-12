#!/usr/bin/env python3
"""直近の周回の録画から、ブレーキの効き (負のスロットルと実際の減速度) と目標速度の超過を出す。
usage: brake_stat.py [bag のディレクトリ]   (省略で ~/bags の最新。録画中でも読める)"""
import glob, os, sqlite3, sys
import numpy as np
from rclpy.serialization import deserialize_message
from minicar_msgs.msg import DriveCommand
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
B = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(os.path.expanduser('~/bags/*/')), key=os.path.getmtime)
db = sqlite3.connect('file:' + sorted(glob.glob(B + '/*.db3'))[-1] + '?mode=ro', uri=True)
tp = {n: i for i, n in db.execute('select id,name from topics')}
def rd(name, typ, f):
    return np.array([(t / 1e9, f(deserialize_message(d, typ))) for t, d in db.execute(
        'select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
a = rd('/actuator_cmd', DriveCommand, lambda m: m.throttle_norm)
v = rd('/fusion/odom', Odometry, lambda m: m.twist.twist.linear.x)
tg = rd('/arbiter/speed_target', Float32, lambda m: m.data)
# 最後の走行 (動いていない 5 秒より後ろ) を取り出す
mv = v[np.abs(v[:, 1]) > 0.3]; gap = np.where(np.diff(mv[:, 0]) > 5.0)[0]
t0 = (mv[gap[-1] + 1, 0] if len(gap) else mv[0, 0]) - 1.0; t1 = mv[-1, 0] + 1.0
a, v, tg = (x[(x[:, 0] > t0) & (x[:, 0] < t1)] for x in (a, v, tg))
vi = lambda t: np.interp(t, v[:, 0], v[:, 1]); ti = lambda t: np.interp(t, tg[:, 0], tg[:, 1])
print(f'{os.path.basename(B.rstrip("/"))} 最後の走行 {t1 - t0:.1f} s  スロットル {a[:, 1].min():+.2f}〜{a[:, 1].max():+.2f}  負 {100 * np.mean(a[:, 1] < -0.02):.0f}%  中立 {100 * np.mean(np.abs(a[:, 1]) < 0.02):.0f}%  最高速 {v[:, 1].max():.2f}')
neg = a[:, 1] < -0.02; i = 0; fit = []
print(' t[s]  長さ  スロットル 平均/最小  速度 始→終  減速度  目標 始→終')
while i < len(a):
    if not neg[i]: i += 1; continue
    j = i
    while j + 1 < len(a) and a[j + 1, 0] - a[j, 0] < 0.15 and neg[j + 1]: j += 1
    ta, tb = a[i, 0], a[j, 0]
    if tb - ta >= 0.2:
        va, vb = vi(ta), vi(tb); d = (va - vb) / (tb - ta); fit.append((a[i:j + 1, 1].mean(), d))
        print(f'{ta - t0:5.1f} {tb - ta:5.2f}   {a[i:j + 1, 1].mean():+.2f}/{a[i:j + 1, 1].min():+.2f}      {va:.2f}→{vb:.2f}  {d:5.2f}   {ti(ta):.2f}→{ti(tb):.2f}')
    i = j + 1
if len(fit) >= 3:
    k, b = np.polyfit([-f[0] for f in fit], [f[1] for f in fit], 1); print(f'当てはめ: 減速度 ≈ {b:.2f} + {k:.2f} × |スロットル|')
ov = vi(tg[:, 0]) - tg[:, 1]
print(f'目標の超過 (実−目標): 最大 {ov.max():.2f} m/s、0.5 以上 {100 * np.mean(ov > 0.5):.0f}%、1.0 以上 {100 * np.mean(ov > 1.0):.0f}%')
