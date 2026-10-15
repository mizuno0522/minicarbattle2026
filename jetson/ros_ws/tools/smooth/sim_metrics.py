#!/usr/bin/env python3
"""sim の bag (run.sh の録画) で、速度指令の揺れ・ブレーキの入り方・スロットルの反転を数える。usage: sim_metrics.py <bag...>"""
import sys, glob, sqlite3, numpy as np
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
from minicar_msgs.msg import DriveCommand
for bag in sys.argv[1:]:
    c = sqlite3.connect(glob.glob(bag + '/*.db3')[0]); tid = {n: i for i, n in c.execute('select id,name from topics')}
    def rd(name, T, f):
        if name not in tid: return np.zeros((0, 2))
        return np.array([(ts * 1e-9, f(deserialize_message(b, T))) for ts, b in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tid[name],))])
    od = rd('/sim/odom_truth', Odometry, lambda m: m.twist.twist.linear.x)
    th = rd('/actuator_cmd', DriveCommand, lambda m: m.throttle_norm)
    tg = rd('/arbiter/speed_target', Float32, lambda m: m.data)
    mv = od[:, 1] > 0.3; t0, t1 = od[mv, 0][0], od[mv, 0][-1]
    s = lambda a: a[(a[:, 0] >= t0) & (a[:, 0] <= t1)]
    th, tg = s(th), s(tg); T = t1 - t0
    g = np.arange(t0, t1, 0.05); y = np.interp(g, tg[:, 0], tg[:, 1]); ma = np.convolve(y, np.ones(10) / 10, 'same'); jit = (y - ma)[10:-10].std()
    x = th[:, 1]; ent = np.where((x[1:] < -0.3) & (x[:-1] >= -0.3))[0]
    full = np.mean(x <= -0.8) * 100
    gg = np.arange(t0, t1, 0.25); yy = np.interp(gg, th[:, 0], x); dd = np.diff(yy); sg = np.sign(np.where(np.abs(dd) < 0.03, 0, dd)); sg = sg[sg != 0]
    rev = (sg[1:] * sg[:-1] < 0).sum() / T * 60
    a = np.gradient(np.interp(g, od[:, 0], od[:, 1]), 0.05); a = np.convolve(a, np.ones(5) / 5, 'same')
    print(f'{bag.rstrip("/").split("/")[-1]:<14} 走行 {T:5.1f} s  目標の揺れ RMS {jit:.3f}  ブレーキ {len(ent)/T*60:5.1f} 回/分  全開ブレーキ {full:4.1f}%  '
          f'スロットル反転 {rev:5.1f} 回/分  |加速度|>2 の時間 {np.mean(np.abs(a)>2)*100:4.1f}%')
