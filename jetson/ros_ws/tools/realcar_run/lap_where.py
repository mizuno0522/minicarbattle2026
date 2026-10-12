#!/usr/bin/env python3
"""周回のどこで時間を使っているか (速度帯ごとの時間、目標と実速度、ブレーキの効き)。
usage: lap_where.py <bag の写しのディレクトリ>
★ 録画中の bag を直接開かない (2026-10-12: 読んだ直後に recorder が database is locked で落ちた)。cp した写しを渡す。"""
import glob, sys, numpy as np
import sqlite3
from rclpy.serialization import deserialize_message
from minicar_msgs.msg import DriveCommand
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
db = sqlite3.connect('file:' + sorted(glob.glob(sys.argv[1] + '/*.db3'))[-1] + '?mode=ro&immutable=1', uri=True)
tp = {n: i for i, n in db.execute('select id,name from topics')}
def rd(name, typ, f):
    return np.array([(t / 1e9,) + tuple(f(deserialize_message(d, typ))) for t, d in db.execute(
        'select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
o = rd('/fusion/odom', Odometry, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x))
tg = rd('/arbiter/speed_target', Float32, lambda m: (m.data,))
a = rd('/actuator_cmd', DriveCommand, lambda m: (m.throttle_norm,))
mv = o[np.abs(o[:, 3]) > 0.3]; gaps = np.where(np.diff(mv[:, 0]) > 3.0)[0]
st = [mv[0, 0]] + [mv[g + 1, 0] for g in gaps]; en = [mv[g, 0] for g in gaps] + [mv[-1, 0]]
for s, e in zip(st, en):
    if e - s < 4: continue
    k = (o[:, 0] >= s) & (o[:, 0] <= e); t = o[k, 0]; x = o[k, 1]; y = o[k, 2]; v = o[k, 3]; dt = np.diff(t, append=t[-1])
    T = np.interp(t, tg[:, 0], tg[:, 1]); TH = np.interp(t, a[:, 0], a[:, 1])
    print(f'=== 走行 {e - s:.1f} s  平均 {np.sum(v * dt) / (e - s):.2f} m/s  最高 {v.max():.2f}  スロットル {TH.min():+.2f}〜{TH.max():+.2f}')
    for lo, hi in ((0, 0.8), (0.8, 1.5), (1.5, 2.2), (2.2, 9)):
        m = (v >= lo) & (v < hi)
        print(f'  速度 {lo:.1f}-{hi:.1f}: {dt[m].sum():5.1f} s | 目標が上 (+0.3 以上) {dt[m & (T > v + 0.3)].sum():4.1f} / 目標が下 {dt[m & (T <= v)].sum():4.1f} / スロットル<=0 {dt[m & (TH <= 0.0)].sum():4.1f}')
    print(f'  目標 0.3 未満 {dt[T < 0.3].sum():.1f} s、目標の平均 {np.sum(T * dt) / (e - s):.2f} m/s、目標超過 1.0 以上 {dt[v - T > 1.0].sum():.1f} s')
    # 2 秒ごとの位置・実速度・目標・スロットル
    print('  ' + ' '.join(f'[{tt - s:4.1f}s ({np.interp(tt, t, x):4.1f},{np.interp(tt, t, y):3.1f}) v{np.interp(tt, t, v):.1f} 目{np.interp(tt, t, T):.1f} thr{np.interp(tt, t, TH):+.2f}]\n ' for tt in np.arange(s, e, 1.0)))
    # ブレーキ区間
    ak = a[(a[:, 0] >= s) & (a[:, 0] <= e)]; neg = ak[:, 1] < -0.02; i = 0; vi = lambda q: np.interp(q, t, v)
    while i < len(ak):
        if not neg[i]: i += 1; continue
        j = i
        while j + 1 < len(ak) and ak[j + 1, 0] - ak[j, 0] < 0.15 and neg[j + 1]: j += 1
        ta, tb = ak[i, 0], ak[j, 0]
        if tb - ta >= 0.2: print(f'  ブレーキ {ta - s:5.1f}s {tb - ta:4.2f}s thr {ak[i:j + 1, 1].mean():+.2f}/{ak[i:j + 1, 1].min():+.2f}  {vi(ta):.2f}→{vi(tb):.2f} m/s  減速 {(vi(ta) - vi(tb)) / (tb - ta):.2f}')
        i = j + 1
