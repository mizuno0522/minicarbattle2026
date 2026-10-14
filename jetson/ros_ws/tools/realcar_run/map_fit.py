#!/usr/bin/env python3
"""照合の地図の案ごとに、本当の姿勢 (truth_*.npz) に置いたスキャンの適合度を区間別に出す (探索なし)。usage: map_fit.py <bag ...>
適合度が 0.55 を割る割合が、その区間で照合が捨てられる割合の目安。地図の案は下の MAPS。"""
import sys, os, glob, math, sqlite3, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_fusion/scripts'); sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from scan_match import ScanMatcher, DistanceField, scan_to_points
from course import WALLS_M
E5 = [(7.25, 2.08, 8.20, 2.08), (7.35, 3.10, 8.25, 3.10), (7.10, 4.53, 8.15, 4.53), (6.05, 3.25, 6.60, 3.25), (3.50, 3.45, 4.15, 3.45)]
E2 = E5[:2] + E5[3:4]
EA = E5 + [(5.62, 4.865, 6.36, 4.865), (1.75, 4.50, 3.29, 5.04), (0.18, 5.39, 0.46, 5.97), (0.14, 1.04, 0.61, 0.64), (9.11, 6.27, 10.12, 5.67), (10.11, 1.37, 10.10, 2.56),
           (10.52, 1.33, 10.52, 2.57), (9.68, 3.18, 9.84, 3.02), (10.08, 5.16, 10.18, 5.03), (0.51, 5.94, 1.08, 5.94)]
MAPS = {'図面': [], '+トンネル 2 枚と坂': E2, '+5 枚': E5, '+全部 15 枚': EA}
DROP = '--drop' in sys.argv
def main():
    sys.argv = [a for a in sys.argv if a != '--drop']
    H = os.path.dirname(os.path.abspath(__file__)); M = {k: ScanMatcher(DistanceField(list(WALLS_M) + v, res=0.02)) for k, v in MAPS.items()}; R = []
    for B in [a.rstrip('/') for a in sys.argv[1:]]:
        d = np.load(f'{H}/truth_{os.path.basename(B)}.npz'); T = d['t']; res = np.hypot(d['x'] - d['xs'], d['y'] - d['ys'])
        db = sqlite3.connect('file:' + glob.glob(B + '/*.db3')[0] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}; last = 0
        for ts, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/scan'],)):
            m = deserialize_message(data, LaserScan); t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; i = np.searchsorted(T, t)
            if i >= len(T) or abs(T[i] - t) > 0.02 or d['inl'][i] < 0.5 or res[i] > 0.08 or t - last < 0.1: continue
            last = t; ang = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
            pts = scan_to_points(ang, np.asarray(m.ranges, float), m.range_max, min_range=max(0.05, m.range_min), stride=max(1, int(round(math.radians(1.0) / m.angle_increment))))
            tr = (d['xs'][i], d['ys'][i], d['yaw'][i]); R.append((tr[0], tr[1]) + tuple(max(0.0, 1.0 - math.sqrt(mm.cost(tr, mm.drop_beyond(tr, pts, 0.4) if DROP else pts)) / mm.max_corr) for mm in M.values()))
    R = np.array(R); x, y = R[:, 0], R[:, 1]
    Z = [('L1', (y < 1.9) & (x >= 2.5) & (x < 8.0)), ('東 入口', (x >= 8.0) & (y < 1.9)), ('東 出口', (x >= 8.0) & (y >= 1.9) & (y < 3.2)), ('L2 前半', (y >= 1.9) & (y < 3.4) & (x >= 6.2) & (x < 8.0)), ('L2 後半', (y >= 1.9) & (y < 3.4) & (x >= 4.4) & (x < 6.2)),
         ('真ん中の U', (x < 4.4) & (x >= 1.75) & (y >= 1.9) & (y < 4.75)), ('L3', (y >= 3.4) & (y < 4.9) & (x >= 4.4) & (x < 8.4)), ('北東の角', (x >= 8.4) & (y >= 3.2)), ('北の直線', (y >= 4.9) & (x >= 1.5) & (x < 8.4)), ('西の外周', (x < 1.75) | ((x < 2.5) & (y < 1.9))), ('全体', x > -9)]
    print('本当の姿勢での適合度 中央 (0.55 未満の割合)。スキャン', len(R)); print(f'{"":10s}' + ''.join(f'{k:>18s}' for k in MAPS))
    for nm, k in Z:
        if k.sum() > 5: print(f'{nm:10s}' + ''.join(f'   {np.median(R[k, 2 + j]):.2f} ({100 * np.mean(R[k, 2 + j] < 0.55):3.0f}%)   ' for j in range(len(MAPS))) + f' {k.sum()} 枚')


if __name__ == '__main__':
    main()
