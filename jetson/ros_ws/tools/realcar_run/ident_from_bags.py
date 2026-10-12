#!/usr/bin/env python3
"""実機の録画から、sim の車両モデルに入れる特性を取り出す (閉じた bag を渡す)。
usage: ident_from_bags.py <bag> [<bag> ...] [--out ident.json]
出すもの: 舵の指令 → 実際の曲率 (左右別) と遅れ、スロットル → 前後加速度 (IMU)、ブレーキの強さ → 減速度、
          横加速度の分布 (全体・人工芝)、スロットル上限付近の速度。位置・速度は車載の推定 (車輪速センサなし)。"""
import sqlite3, glob, sys, json, math, numpy as np
from rclpy.serialization import deserialize_message
from minicar_msgs.msg import DriveCommand
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
args = [a for a in sys.argv[1:] if not a.startswith('--')]; out = sys.argv[sys.argv.index('--out') + 1] if '--out' in sys.argv else None
if out in args: args.remove(out)
ST, AX, BR, LAT, VT = [], [], [], [], []
lags = []
for B in args:
    db = sqlite3.connect('file:' + sorted(glob.glob(B + '/*.db3'))[-1] + '?mode=ro', uri=True); tp = {n: i for i, n in db.execute('select id,name from topics')}
    def rd(name, typ, f): return np.array([(t / 1e9,) + tuple(f(deserialize_message(d, typ))) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[name],))])
    o = rd('/fusion/odom', Odometry, lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x))
    a = rd('/actuator_cmd', DriveCommand, lambda m: (m.throttle_norm, m.steer_norm)); w = rd('/imu/yaw_rate', Float32, lambda m: (m.data,))
    im = rd('/imu/data_raw', Imu, lambda m: (m.linear_acceleration.x, m.linear_acceleration.y)); la = rd('/imu/lateral_accel', Float32, lambda m: (m.data,))
    t = np.arange(o[0, 0], o[-1, 0], 0.02); v = np.interp(t, o[:, 0], o[:, 3]); x = np.interp(t, o[:, 0], o[:, 1]); y = np.interp(t, o[:, 0], o[:, 2])
    thr = np.interp(t, a[:, 0], a[:, 1]); st = np.interp(t, a[:, 0], a[:, 2]); wz = np.interp(t, w[:, 0], w[:, 1])
    k = np.ones(10) / 10; ax_raw = np.interp(t, im[:, 0], im[:, 1]); still = np.abs(v) < 0.03
    ax = np.convolve(ax_raw - (np.median(ax_raw[still]) if still.sum() > 50 else 0.0), k, 'same'); ay = np.abs(np.interp(t, la[:, 0], la[:, 1]))
    run = v > 0.8
    # 舵の遅れ: 指令と曲率の相関が最大になるずれ
    kap = wz / np.maximum(v, 0.5); best = max(range(0, 21), key=lambda n: np.corrcoef(st[run][:len(st[run]) - n] if n else st[run], kap[run][n:])[0, 1]); lags.append(best * 0.02)
    sd = np.interp(t - best * 0.02, t, st)
    m = run & (v < 3.6); ST += list(zip(sd[m], kap[m], v[m]))
    m2 = (v > 0.5) & (np.abs(wz) < 0.35) & (np.abs(st) < 0.25)       # ほぼ直進のときだけ前後加速度を見る
    thd = np.interp(t - 0.10, t, thr)
    AX += list(zip(thd[m2 & (thd > 0.02)], ax[m2 & (thd > 0.02)], v[m2 & (thd > 0.02)])); BR += list(zip(-thd[m2 & (thd < -0.05)], -ax[m2 & (thd < -0.05)], v[m2 & (thd < -0.05)]))
    turf = (x >= 8.44) & (y >= 3.32); LAT += list(zip(ay[run], turf[run])); VT += list(zip(thr[(thr > 0.3) & (np.abs(st) < 0.15)], v[(thr > 0.3) & (np.abs(st) < 0.15)]))
ST = np.array(ST); AX = np.array(AX); BR = np.array(BR); LAT = np.array(LAT, float); VT = np.array(VT)
R = {'bags': [b.rstrip('/').split('/')[-1] for b in args], 'steer_delay_s': round(float(np.median(lags)), 3), 'steer_curve': [], 'accel': [], 'brake': []}
print(f'録画 {len(args)} 本、舵の遅れ (相関最大) 中央 {np.median(lags):.2f} s (各 {[round(l, 2) for l in lags]})')
print('舵の指令 → 実際の曲率 [1/m] (中央値)。モデル = tan(指令/2.4)/0.21')
for lo in np.arange(-0.8, 0.8, 0.1):
    m = (ST[:, 0] >= lo) & (ST[:, 0] < lo + 0.1)
    if m.sum() < 60: continue
    c = lo + 0.05; kmed = float(np.median(ST[m, 1])); kmod = math.tan(c / 2.4) / 0.21
    R['steer_curve'].append([round(c, 2), round(kmed, 3), int(m.sum())]); print(f'  指令 {c:+.2f}: 曲率 {kmed:+.2f}  (モデル {kmod:+.2f}、比 {kmed / kmod if abs(kmod) > 0.05 else float("nan"):.2f}、{m.sum()} 点)')
print('スロットル → 前後加速度 [m/s2] (IMU、ほぼ直進)。速度帯ごとの中央値')
for vlo, vhi in ((0.5, 1.5), (1.5, 2.5), (2.5, 3.6)):
    row = []
    for lo in np.arange(0.05, 0.50, 0.05):
        m = (AX[:, 0] >= lo) & (AX[:, 0] < lo + 0.05) & (AX[:, 2] >= vlo) & (AX[:, 2] < vhi)
        if m.sum() >= 40: row.append((round(lo + 0.025, 3), round(float(np.median(AX[m, 1])), 2), int(m.sum())))
    R['accel'].append({'v': [vlo, vhi], 'thr_ax_n': row}); print(f'  v {vlo}-{vhi}: ' + ' '.join(f'{c:.2f}:{q:+.2f}' for c, q, _ in row))
print('ブレーキの強さ → 減速度 [m/s2] (IMU、ほぼ直進)')
for lo in np.arange(0.05, 1.0, 0.15):
    m = (BR[:, 0] >= lo) & (BR[:, 0] < lo + 0.15)
    if m.sum() >= 25: R['brake'].append([round(lo + 0.075, 3), round(float(np.median(BR[m, 1])), 2), int(m.sum())]); print(f'  {lo + 0.075:.2f}: {np.median(BR[m, 1]):.2f}  ({m.sum()} 点)')
if len(BR) > 50: kb, b0 = np.polyfit(BR[:, 0], BR[:, 1], 1); R['brake_fit'] = [round(float(b0), 2), round(float(kb), 2)]; print(f'  当てはめ: 減速度 ≈ {b0:.2f} + {kb:.2f} × 強さ')
R['lat_acc'] = {'all_p95': round(float(np.percentile(LAT[:, 0], 95)), 2), 'all_p99': round(float(np.percentile(LAT[:, 0], 99)), 2), 'turf_p95': round(float(np.percentile(LAT[LAT[:, 1] > 0, 0], 95)), 2), 'turf_p99': round(float(np.percentile(LAT[LAT[:, 1] > 0, 0], 99)), 2)}
print('横加速度 [m/s2]:', R['lat_acc'])
m = VT[:, 0] >= 0.36; R['v_at_cap'] = {'thr_ge_0.36_v_p50': round(float(np.median(VT[m, 1])), 2), 'v_p90': round(float(np.percentile(VT[m, 1], 90)), 2)} if m.sum() > 30 else {}; print('スロットル上限付近 (>=0.36・ほぼ直進) の速度:', R['v_at_cap'])
if out: json.dump(R, open(out, 'w'), ensure_ascii=False, indent=1); print('→', out)
