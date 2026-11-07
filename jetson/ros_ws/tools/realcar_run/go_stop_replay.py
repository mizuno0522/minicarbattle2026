#!/usr/bin/env python3
"""go_stop の録画を LidarOdom に通し、本ごとに LiDAR で測った進み・横ずれ・向きを出す (2026-11-05)。
usage: go_stop_replay.py <bag dir> [--csv out.csv]
本の区切りは /actuator_cmd の source=go_stop で スロットル > 0 が始まった時刻。"""
import argparse, math, os, sqlite3, sys, time
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from minicar_msgs.msg import DriveCommand
from std_msgs.msg import Float32
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_odom import LidarOdom

ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('--csv'); a = ap.parse_args()
db = [f for f in os.listdir(a.bag) if f.endswith('.db3')][0]
con = sqlite3.connect(f'file:{os.path.join(a.bag, db)}?mode=ro', uri=True)
tid = {n: i for i, n in con.execute('select id,name from topics')}
cmds = [(t, deserialize_message(d, DriveCommand)) for t, d in con.execute(
    'select timestamp,data from messages where topic_id=? order by timestamp', (tid['/actuator_cmd'],))]
cmds = [(t * 1e-9, m) for t, m in cmds if m.source == 'go_stop']
# 本の始まり: 0 以下 → 正 に変わった時刻
starts = []; prev = 0.0
for t, m in cmds:
    if m.throttle_norm > 0 and prev <= 0: starts.append(t)
    prev = m.throttle_norm
print(f'本数 {len(starts)}')
gyro = np.array([(t * 1e-9, deserialize_message(d, Float32).data) for t, d in con.execute(
    'select timestamp,data from messages where topic_id=? order by timestamp', (tid['/imu/yaw_rate'],))])
out = open(a.csv, 'w') if a.csv else None
if out: out.write('rep,t,x,y,yaw_deg,ok,frac,rms,thr,steer\n')
for k, t0 in enumerate(starts, 1):
    t_end = min(starts[k] - 1.0, t0 + 12) if k < len(starts) else t0 + 12   # 12 s 先は人が車を持って戻している
    lo = LidarOdom(); ci = 0; thr = st = 0.0
    rows = con.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp',
                       (tid['/scan_raw'], int((t0 - 0.3) * 1e9), int(t_end * 1e9))).fetchall()
    tm = []; res = []; dmax = 0.0; t_brake = None; x_brake = None
    for ts, d in rows:
        ts *= 1e-9; m = deserialize_message(d, LaserScan)
        while ci < len(cmds) and cmds[ci][0] <= ts: thr, st = cmds[ci][1].throttle_norm, cmds[ci][1].steer_norm; ci += 1
        c0 = time.perf_counter()
        g = gyro[(gyro[:, 0] >= t0 - 0.3) & (gyro[:, 0] <= ts)]
        yg = float(np.sum(g[1:, 1] * np.diff(g[:, 0]))) if len(g) > 1 else 0.0
        x, y, ok = lo.update_scan(m.ranges, m.angle_min, m.angle_increment, ts, yg); yaw = yg
        tm.append(time.perf_counter() - c0)
        if t_brake is None and thr < 0 and ts > t0: t_brake = ts; x_brake = x
        res.append((ts - t0, x, y, yaw, ok, thr, st))
        if out: out.write(f'{k},{ts - t0:.3f},{x:.3f},{y:.3f},{math.degrees(yaw):.2f},{int(ok)},{lo.frac:.2f},{lo.rms:.3f},{thr:+.2f},{st:+.3f}\n')
    R = np.array([r[:4] for r in res]); okr = np.array([r[4] for r in res])
    xe, ye, yawe = R[-1, 1], R[-1, 2], math.degrees(R[-1, 3])
    cruise = [r for r in res if r[5] > 0 and r[0] > 2.0]
    v = np.diff([r[1] for r in cruise]) / np.diff([r[0] for r in cruise]) if len(cruise) > 3 else [float('nan')]
    st_mean = np.mean([r[6] for r in cruise]) if cruise else float('nan')
    print(f'{k} 本目: 進み {xe:.2f} m・横 {ye:+.2f} m (左+)・向き {yawe:+.1f} 度 | ブレーキ時 {x_brake if x_brake is not None else float("nan"):.2f} m'
          f'→止まるまで {xe - (x_brake or 0):.2f} m | 巡航の実速度 {np.median(v):.2f} m/s・舵の平均 {st_mean:+.3f} | '
          f'照合失敗 {int((~okr).sum())}/{len(okr)}・1 回 p95 {np.percentile(tm, 95) * 1e3:.1f} ms')
