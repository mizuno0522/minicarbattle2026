#!/usr/bin/env python3
"""地図の壁 1 枚ごとに、実際のコースがどれだけずれているか [cm] を録画から出す (2026-11-07 夜、11/8 の練習の 1 周用)。
予選のコースは試走コースと最大 15 cm 違う所があった (ユーザー情報 11/7)。地図は図面 (△3) から作ってある。

usage: wall_offset.py <bag ディレクトリ> [truth.npz] [--min 0.05] [--n 150]
  truth.npz が無ければ先に scan_truth.py <bag> で作る (LiDAR を地図に当て直した姿勢)。
  当たりの良い (inl >= 0.5) スキャンだけを使い、壁から 0.35 m 以内の点を最寄りの壁に割り当て、壁の法線方向の符号付き距離の中央値を出す。
  + は「実際の壁が地図より、壁の法線の向き (= 車が見ていた側から遠ざかる向き) にある」= 通路が地図より広い、− は狭い。
  ★姿勢は地図に当てて出しているので、全体の平行移動ぶんは他の壁に吸われる。1 枚だけずれている壁ほどよく出る。
"""
import sqlite3, glob, sys, os, math, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from course import default_course

args = [a for a in sys.argv[1:] if not a.startswith('--')]
def opt(k, d): return float(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
MIN = opt('--min', 0.05); NMIN = int(opt('--n', 150))
for o in ('--min', '--n'):
    if o in sys.argv: args.remove(sys.argv[sys.argv.index(o) + 1])
B = args[0].rstrip('/')
S = os.path.dirname(os.path.abspath(__file__))
TR = args[1] if len(args) > 1 else os.path.join(S, 'truth_' + os.path.basename(B) + '.npz')
if not os.path.exists(TR):
    sys.exit(f'★ {TR} が無い。先に python3 {S}/scan_truth.py {B}')
z = np.load(TR)
W = np.asarray(default_course(use_shortcut=False, narrow_divider=True).wall_segments(), float)
a0 = W[:, :2]; dv = W[:, 2:] - a0; L = np.maximum(1e-9, np.hypot(dv[:, 0], dv[:, 1]))
nrm = np.stack([-dv[:, 1] / L, dv[:, 0] / L], 1)          # 壁の左手の法線

db = sqlite3.connect('file:' + sorted(glob.glob(B + '/*.db3'))[-1] + '?mode=ro', uri=True)
tp = {n: i for i, n in db.execute('select id,name from topics')}
acc = [[] for _ in range(len(W))]
ang = None; used = 0
for ts, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp['/scan'],)):
    m = deserialize_message(data, LaserScan); t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    i = np.searchsorted(z['t'], t)
    if i <= 0 or i >= len(z['t']) or z['t'][i] - t > 0.05 or z['inl'][i] < 0.5: continue
    x, y, th = z['x'][i], z['y'][i], z['yaw'][i]
    if ang is None: ang = m.angle_min + m.angle_increment * np.arange(len(m.ranges))
    r = np.asarray(m.ranges, float)[::2]; aa = ang[::2]
    k = np.isfinite(r) & (r > 0.25) & (r < 6.0)
    P = np.stack([x + r[k] * np.cos(th + aa[k]), y + r[k] * np.sin(th + aa[k])], 1)
    u = np.clip(((P[:, None, :] - a0[None]) * dv[None]).sum(2) / (L[None] ** 2), 0, 1)
    q = a0[None] + u[..., None] * dv[None]; e = P[:, None, :] - q
    dist = np.hypot(e[..., 0], e[..., 1]); j = dist.argmin(1); dm = dist[np.arange(len(P)), j]
    ok = (dm < 0.35) & (u[np.arange(len(P)), j] > 0.02) & (u[np.arange(len(P)), j] < 0.98)   # 端の角は除く
    # 車が見ている側を + にそろえる: 点の符号付き距離を「車→壁」の向きで測る
    sgn = np.sign(((P - np.array([x, y])) * nrm[j]).sum(1))
    sd = (e[np.arange(len(P)), j] * nrm[j]).sum(1) * sgn
    for jj, d in zip(j[ok], sd[ok]): acc[jj].append(d)
    used += 1
print(f'{os.path.basename(B)}: 使ったスキャン {used}')
rows = []
for jj, v in enumerate(acc):
    if len(v) < NMIN: continue
    v = np.array(v); rows.append((np.median(v), len(v), jj, np.percentile(v, 25), np.percentile(v, 75)))
rows.sort(key=lambda r: -abs(r[0]))
print('壁  始点 → 終点                      ずれ(中央)  四分位       点数   ( + = 実際の壁が地図より遠い = 通路が広い )')
for med, n, jj, q1, q3 in rows:
    mark = '★' if abs(med) >= MIN else '  '
    print(f'{mark}{jj:3d} ({W[jj,0]:5.2f},{W[jj,1]:5.2f})→({W[jj,2]:5.2f},{W[jj,3]:5.2f})  {med*100:+6.1f} cm  {q1*100:+5.1f}〜{q3*100:+5.1f}  {n:6d}')
print(f'★ = |ずれ| >= {MIN*100:.0f} cm。点が {NMIN} 未満の壁は出していない')
