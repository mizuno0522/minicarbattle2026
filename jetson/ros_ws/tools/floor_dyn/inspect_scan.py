#!/usr/bin/env python3
"""replay_floor と同じ流れで 1 本を回し、走行中に 1.5 m 以内の「壁の続き」を一番多く捨てたスキャンを図にする。
usage: inspect_scan.py BAG OUT.png"""
import sys, os, math
import numpy as np
sys.argv_saved = sys.argv; bag, outp = sys.argv[1], sys.argv[2]; sys.argv = [sys.argv[0]]
HERE = os.path.dirname(os.path.abspath(__file__))
exec(open(os.path.join(HERE, 'replay_floor.py'), encoding='utf-8').read().split('\ndef local_drop')[0])
from rclpy.serialization import deserialize_message
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
src = open(os.path.join(HERE, 'replay_floor.py'), encoding='utf-8').read()
exec(src[src.index('class SqliteReader'):src.index('def run(bag)')])
rd = SqliteReader(bag); rd.set_filter(['/scan_raw', '/fusion/odom', '/fusion/loc_doubt'])
types = {'/scan_raw': LaserScan, '/fusion/odom': Odometry, '/fusion/loc_doubt': Bool}
fm = FloorModel(a=A_NOW, b=0.0, h=H_NOW)
pose, tp, doubt, vel, ang, best = None, -1e9, False, 0, None, None
for topic, data, ts in rd:
    t = ts * 1e-9; m = deserialize_message(data, types[topic])
    if topic == '/fusion/odom':
        q = m.pose.pose.orientation
        pose = (m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))); tp = t; vel = abs(m.twist.twist.linear.x); continue
    if topic == '/fusion/loc_doubt':
        doubt = m.data; continue
    r = np.asarray(m.ranges, float)
    if ang is None: ang = m.angle_min + np.arange(r.size) * m.angle_increment
    near = keep = None
    if pose is not None and not doubt and t - tp < 0.1:
        near, keep = MG.masks(r, ang, *pose)
    d_, s_, g, ni = fm.step(r, ang, m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, near, keep)
    if near is None or vel < 0.3: continue
    v = np.isfinite(r); rr = np.where(v, r, 0)
    X = pose[0] + rr * np.cos(pose[2] + ang); Y = pose[1] + rr * np.sin(pose[2] + ang)
    dmap = np.where(v, DF.lookup(X, Y), np.inf)
    kw = v & ~d_ & (dmap < 0.15); cont = np.zeros(r.size, bool)
    for k in (1, 2, 3):
        for sh in (k, -k):
            cont |= np.roll(kw, sh) & (np.abs(np.roll(rr, sh) - rr) < 0.03 + 0.005 * k)
    cd = d_ & cont & (dmap < 0.15) & (r < 1.5)
    if best is None or cd.sum() > best[0]:
        best = (int(cd.sum()), t, r.copy(), d_.copy(), cd.copy(), pose, g, s_, ni, dmap.copy())
n, t, r, d_, cd, pose, g, s_, ni, dmap = best
print(f'最多 {n} 点 t={t:.2f} 状態 {s_} pitch {math.degrees(-g[0]):+.2f} roll {math.degrees(g[1]):+.2f} 当てはまり {ni} pose {pose}')
v = np.isfinite(r); rr = np.where(v, r, 0)
X = pose[0] + rr * np.cos(pose[2] + ang); Y = pose[1] + rr * np.sin(pose[2] + ang)
z = H_NOW + g[0] * rr * np.cos(ang) + g[1] * rr * np.sin(ang)
fig, ax = plt.subplots(1, 2, figsize=(14, 6))
for w in WALLS_M: ax[0].plot([w[0], w[2]], [w[1], w[3]], 'k-', lw=1)
ax[0].plot(X[v & ~d_], Y[v & ~d_], '.', ms=2, c='tab:blue', label='残した')
ax[0].plot(X[d_ & ~cd], Y[d_ & ~cd], '.', ms=3, c='tab:orange', label='捨てた')
ax[0].plot(X[cd], Y[cd], 'x', ms=5, c='red', label='捨てた (壁の続き・1.5 m 以内)')
ax[0].plot(*pose[:2], 'g^'); ax[0].set_aspect('equal')
ax[0].set_xlim(pose[0] - 3, pose[0] + 3); ax[0].set_ylim(pose[1] - 3, pose[1] + 3); ax[0].legend(fontsize=8)
ax[1].plot(np.degrees(ang)[v], r[v], '.', ms=2, c='tab:blue'); ax[1].plot(np.degrees(ang)[d_], r[d_], '.', ms=3, c='tab:orange')
ax[1].plot(np.degrees(ang)[cd], r[cd], 'x', ms=5, c='red'); ax[1].set_xlabel('angle deg'); ax[1].set_ylabel('range m'); ax[1].set_ylim(0, 6)
ax2 = ax[1].twinx(); ax2.plot(np.degrees(ang)[v], z[v] * 1000, ',', c='gray'); ax2.set_ylabel('当てた傾きでの高さ mm'); ax2.set_ylim(-60, 140)
fig.suptitle(f'{os.path.basename(bag)} t={t:.1f} pitch {math.degrees(-g[0]):+.2f} roll {math.degrees(g[1]):+.2f} 状態{s_}')
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
fig.savefig(outp, dpi=90)
