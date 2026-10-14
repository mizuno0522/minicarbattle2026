#!/usr/bin/env python3
"""本当の姿勢 (truth_*.npz) に置いたスキャンの点のうち、地図の壁から 0.12 m 以上離れた点 (地図に無い物) を地図座標に積む。
usage: offmap.py <bag ...>  → offmap.npz (cells 0.05 m: 地図に無い点の数 off / 通った点の数 all)、offmap.png"""
import sys, os, glob, math, sqlite3, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_fusion/scripts'); sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from scan_match import DistanceField
from course import WALLS_M
H = os.path.dirname(os.path.abspath(__file__)); F = DistanceField(WALLS_M, res=0.02); RES = 0.05; X0, Y0, NX, NY = -0.5, -0.5, 240, 160
off = np.zeros((NY, NX)); al = np.zeros((NY, NX)); src = []
for B in [a.rstrip('/') for a in sys.argv[1:]]:
    d = np.load(f'{H}/truth_{os.path.basename(B)}.npz'); T = d['t']; res = np.hypot(d['x'] - d['xs'], d['y'] - d['ys'])
    db = sqlite3.connect('file:' + glob.glob(B + '/*.db3')[0] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}; last = 0
    for ts, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/scan'],)):
        m = deserialize_message(data, LaserScan); t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; i = np.searchsorted(T, t)
        if i >= len(T) or abs(T[i] - t) > 0.02 or d['inl'][i] < 0.6 or res[i] > 0.05 or t - last < 0.1: continue
        last = t; r = np.asarray(m.ranges, float)[::4]; a = (m.angle_min + np.arange(len(m.ranges)) * m.angle_increment)[::4]; k = np.isfinite(r) & (r > 0.25) & (r < 6.0)
        th = d['yaw'][i]; px = d['xs'][i] + r[k] * np.cos(a[k] + th); py = d['ys'][i] + r[k] * np.sin(a[k] + th); dist = F.lookup(px, py)
        ix = ((px - X0) / RES).astype(int); iy = ((py - Y0) / RES).astype(int); g = (ix >= 0) & (ix < NX) & (iy >= 0) & (iy < NY)
        np.add.at(al, (iy[g], ix[g]), 1); o = g & (dist > 0.12); np.add.at(off, (iy[o], ix[o]), 1)
        src.extend(zip(px[o], py[o], np.full(o.sum(), d['xs'][i]), np.full(o.sum(), d['ys'][i])))
np.savez(f'{H}/offmap.npz', off=off, all=al, src=np.array(src))
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(16, 10)); im = ax.imshow(np.where(off >= 15, off, np.nan), origin='lower', extent=(X0, X0 + NX * RES, Y0, Y0 + NY * RES), cmap='hot_r', vmax=np.percentile(off[off >= 15], 97))
for w in np.asarray(WALLS_M, float): ax.plot(w[[0, 2]], w[[1, 3]], 'b-', lw=1.2)
ax.set_xticks(np.arange(0, 11.1, 0.5)); ax.set_yticks(np.arange(0, 7.1, 0.5)); ax.grid(alpha=0.3); ax.set_aspect('equal'); plt.colorbar(im, shrink=0.6); ax.set_title('off-map scan points (>= 0.12 m from mapped walls), count per 5 cm cell; blue = map')
fig.savefig(f'{H}/offmap.png', dpi=90, bbox_inches='tight'); print('地図に無い点の割合 %.1f%%' % (100 * off.sum() / al.sum()))
