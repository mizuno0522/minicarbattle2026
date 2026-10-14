#!/usr/bin/env python3
"""地図の案ごとに、本当の姿勢から探索を始めたとき探索がどこへ動くか (進行方向 / 横方向) を x・区間ごとに出す。
usage: map_pull.py <bag ...>   動く = その場所で地図と実物が食い違っていて、照合を採ると位置がそちらへ引かれる。"""
import sys, os, glob, math, sqlite3, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_fusion/scripts'); sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from scan_match import ScanMatcher, DistanceField, scan_to_points
from course import WALLS_M
import map_fit as MF
MAPS = {k: MF.MAPS[k] for k in ('図面', '+全部 15 枚')}
H = os.path.dirname(os.path.abspath(__file__)); M = {k: ScanMatcher(DistanceField(list(WALLS_M) + v, res=0.02)) for k, v in MAPS.items()}; R = []
for B in [a.rstrip('/') for a in sys.argv[1:]]:
    d = np.load(f'{H}/truth_{os.path.basename(B)}.npz'); T = d['t']; res = np.hypot(d['x'] - d['xs'], d['y'] - d['ys'])
    db = sqlite3.connect('file:' + glob.glob(B + '/*.db3')[0] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}; last = 0
    for ts, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/scan'],)):
        m = deserialize_message(data, LaserScan); t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; i = np.searchsorted(T, t)
        if i >= len(T) or abs(T[i] - t) > 0.02 or d['inl'][i] < 0.5 or res[i] > 0.08 or t - last < 0.15: continue
        last = t; ang = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
        pts = scan_to_points(ang, np.asarray(m.ranges, float), m.range_max, min_range=max(0.05, m.range_min), stride=max(1, int(round(math.radians(1.0) / m.angle_increment))))
        tr = (d['xs'][i], d['ys'][i], d['yaw'][i]); c, s = math.cos(tr[2]), math.sin(tr[2]); row = [tr[0], tr[1]]
        for mm in M.values():
            p, _, fit = mm.search(tr, pts); ex, ey = p[0] - tr[0], p[1] - tr[1]; row += [ex * c + ey * s, -ex * s + ey * c, fit, mm.inlier_ratio(p, pts)]
        R.append(row)
R = np.array(R); np.save(f'{H}/map_pull.npy', R); x, y = R[:, 0], R[:, 1]
Z = [('L1 (東へ)', (y < 1.9) & (x >= 2.5) & (x < 8.0), x), ('L2 (西へ)', (y >= 1.9) & (y < 3.3) & (x >= 4.4) & (x < 8.6), x), ('L3 (東へ)', (y >= 3.4) & (y < 4.7) & (x >= 4.4) & (x < 8.6), x), ('北 (西へ)', (y >= 4.9) & (x >= 1.5) & (x < 8.6), x)]
for nm, k, ax in Z:
    print(nm, ' x の区切り 0.5 m ごと: 進行方向 / 横方向 に動いた量の中央 [m] (適合度, 壁に乗る割合)')
    for j, mk in enumerate(MAPS):
        print(f'  {mk:12s} ' + ' '.join(f'{xb:.1f}:{np.median(R[s, 2 + 4 * j]):+.2f}/{np.median(R[s, 3 + 4 * j]):+.2f}({np.median(R[s, 4 + 4 * j]):.2f},{np.median(R[s, 5 + 4 * j]):.2f})' for xb in np.arange(1.5, 8.6, 0.5) for s in [k & (x >= xb) & (x < xb + 0.5)] if s.sum() > 3))
