#!/usr/bin/env python3
"""広い場所で一定の舵・一定のスロットルで N 周まわる (2026-11-05)。前進のみ・後退なし。
1 周ごと (ジャイロの積分が 360 度進むごと) に、今のスキャンを出発時のスキャンに重ね (回転+平行移動の ICP)、
  ジャイロの向きのずれ (1 周で何度ずれるか = ジャイロの倍率) と、出発点からのずれ (円がどれだけ流れるか) を出す。
走る円弧の上 (1.2 m 先まで・幅 ±0.25 m) に物があればブレーキで止める。終わりもブレーキ (最長 1.0 s、FW は 1.2 s で後退に入る)。
usage: circle_run.py [--dir right|left] [--laps 10] [--steer 1.0] [--throttle 0.14]   (cmd_arbiter は止めておく → circle_run.sh)
結果は circle_<時刻>.csv (スキャンごと) と画面の 1 周ごとの表"""
import argparse, math, os, time
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial import cKDTree
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from no_reverse import NoReverse
NR = NoReverse()

ap = argparse.ArgumentParser()
ap.add_argument('--dir', choices=['right', 'left'], default='right')
ap.add_argument('--laps', type=float, default=10.0)
ap.add_argument('--steer', type=float, default=1.0)          # 舵の大きさ (0〜1)。1.0 で半径 ~0.72 m (10/28)
ap.add_argument('--throttle', type=float, default=0.14)
ap.add_argument('--brake', type=float, default=-0.8)
ap.add_argument('--max-time', type=float, default=150.0)
a = ap.parse_args()
if not (0.0 < a.throttle <= 0.18): raise SystemExit('★ throttle は 0〜0.18 (旋回は低速だけ)')
if not (0.2 <= a.steer <= 1.0 and 0.5 <= a.laps <= 20): raise SystemExit('★ steer は 0.2〜1.0、laps は 0.5〜20')
if not (-0.8 <= a.brake < 0.0): raise SystemExit('★ brake は -0.8〜0')
SIGN = -1.0 if a.dir == 'right' else 1.0                       # steer_norm + が左
STEER = SIGN * a.steer
R_EST = 0.72 / a.steer                                          # 円の半径の目安 (LiDAR 位置、10/28 舵いっぱい 0.72 m)
S = os.path.dirname(os.path.abspath(__file__))
rclpy.init(); n = rclpy.create_node('circle_run')
st = dict(yaw=0.0, t_wz=None, scan=None, t_scan=0.0, arc=9.9, new=False)


def cb_wz(m):
    now = time.monotonic()
    if st['t_wz'] is not None: st['yaw'] += m.data * min(0.05, now - st['t_wz'])
    st['t_wz'] = now


def cb_scan(m):
    r = np.asarray(m.ranges, float); ang = m.angle_min + np.arange(r.size) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.15) & (r < 30.0)
    x, y = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
    # 走る円弧: 中心 (0, SIGN*R)。円からの距離が 0.25 m 以内で、前方 (中心から見て 0〜100 度先) かつ 1.2 m 以内
    cy = SIGN * R_EST
    dc = np.hypot(x, y - cy)
    th = np.arctan2(x, SIGN * (cy - y))                         # 中心から見た進んだ角度 (今の位置が 0)
    on = (np.abs(dc - R_EST) < 0.25) & (th > 0) & (th < math.radians(100)) & (np.hypot(x, y) < 1.2)
    st['arc'] = float(np.min(np.hypot(x, y)[on])) if on.any() else 9.9
    st['scan'] = np.column_stack([x, y])[::2]; st['t_scan'] = time.monotonic(); st['new'] = True


n.create_subscription(Float32, '/imu/yaw_rate', cb_wz, 50)
n.create_subscription(LaserScan, '/scan_raw', cb_scan, qos_profile_sensor_data)
pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10)


def send(thr, steer):
    thr = NR.filter(thr)                                  # 後退させない
    m = DriveCommand(); m.source = 'circle_run'; m.use_raw_throttle = True
    m.throttle_norm = float(thr); m.steer_norm = float(steer); pub.publish(m)


def icp_rigid(ref, src, th0, iters=60):
    """src を ref に重ねる (回転 th・平行移動 t)。初期の回転 th0。返り値 th, t, 一致率, rms"""
    tree = cKDTree(ref); th = th0; t = np.zeros(2); frac = 0.0; rms = 9.9
    for it in range(iters):
        thr = 0.8 if it < 15 else (0.3 if it < 30 else 0.12)
        c, s = math.cos(th), math.sin(th); A = src @ np.array([[c, s], [-s, c]]) + t
        d, idx = tree.query(A, distance_upper_bound=thr); m = np.isfinite(d); frac = m.mean()
        if m.sum() < 40: return th, t, frac, 9.9
        k = d[m] <= np.quantile(d[m], 0.8); P = A[m][k]; Q = ref[idx[m][k]]
        pc, qc = P.mean(0), Q.mean(0); H = (P - pc).T @ (Q - qc)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c, s = math.cos(dth), math.sin(dth); R = np.array([[c, -s], [s, c]])
        t_new = R @ t + qc - R @ pc; dt_ = float(np.hypot(*(t_new - t))); th += dth; t = t_new
        rms = float(np.sqrt(np.mean(d[m][k] ** 2)))
        if abs(dth) < 1e-5 and dt_ < 1e-4 and it >= 30: break
    return th, t, frac, rms


def wait(sec):
    t = time.monotonic()
    while time.monotonic() - t < sec: send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)


wait(1.0)
if time.monotonic() - st['t_scan'] > 0.5: raise SystemExit('★ /scan_raw が来ない')
if st['arc'] < 1.2: raise SystemExit(f'★ 走る円弧の上 {st["arc"]:.2f} m に物。発進しない')
ref = st['scan'].copy()
stamp = time.strftime('%Y%m%d_%H%M%S'); out = open(f'{S}/circle_{stamp}.csv', 'w')
out.write('t,phase,throttle,steer,yaw_deg,arc\n')
print(f'{a.dir} 旋回: 舵 {STEER:+.2f}・スロットル {a.throttle:.2f}・{a.laps:g} 周 (半径の目安 {R_EST:.2f} m)。Ctrl-C で止める', flush=True)
st['yaw'] = 0.0; t0 = tp = time.monotonic(); phase = 'go'; why = '周回数'; tb = None; lap_t = [0.0]; lap_rows = []
goal = math.radians(360.0 * a.laps)
try:
    while True:
        rclpy.spin_once(n, timeout_sec=0.01); now = time.monotonic(); t = now - t0
        yaw_abs = abs(st['yaw'])
        if phase == 'go':
            k = int(yaw_abs // (2 * math.pi))
            if k >= len(lap_t):                                 # 1 周したところでスキャンを重ねる
                lap_t.append(t)
                th, tr, frac, rms = icp_rigid(ref, st['scan'], st['yaw'] - math.copysign(2 * math.pi * k, st['yaw']))
                # ジャイロでは 360k 度回った。スキャンの向き th は「出発時からの残りの角度」 (0 なら一致)
                g_err = math.degrees(((st['yaw'] - math.copysign(2 * math.pi * k, st['yaw'])) - th + math.pi) % (2 * math.pi) - math.pi)
                lap_rows.append((k, t, lap_t[-1] - lap_t[-2], math.degrees(th), g_err, tr[0], tr[1], frac, rms))
                print(f'  {k} 周 {t:6.1f} s (この周 {lap_t[-1] - lap_t[-2]:4.1f} s): ジャイロとスキャンの向きの差 {g_err:+5.1f} 度、'
                      f'出発点からのずれ x {tr[0]:+.2f} y {tr[1]:+.2f} m (一致率 {frac:.2f}・rms {rms:.3f})', flush=True)
            if yaw_abs >= goal: phase = 'brake'; tb = now
            if st['arc'] < 0.8: phase = 'brake'; tb = now; why = f'円弧の上 {st["arc"]:.2f} m に物'
            if now - st['t_scan'] > 0.3: phase = 'brake'; tb = now; why = 'スキャンが途絶えた'
            if t > a.max_time: phase = 'brake'; tb = now; why = '時間切れ'
        if phase == 'brake' and now - tb > 1.0: break
        thr = a.throttle if phase == 'go' else a.brake
        send(thr, STEER if phase == 'go' else 0.0)
        if st['new']:
            st['new'] = False; out.write(f'{t:.3f},{phase},{thr:+.2f},{STEER:+.2f},{math.degrees(st["yaw"]):+.1f},{st["arc"]:.2f}\n')
except KeyboardInterrupt:
    why = 'Ctrl-C'
    t1 = time.monotonic()
    while time.monotonic() - t1 < 0.8: send(a.brake, 0.0); rclpy.spin_once(n, timeout_sec=0.02)
finally:
    for _ in range(40): send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)
    out.close()
print(f'止めた理由: {why}。ジャイロで {math.degrees(st["yaw"]):+.0f} 度 ({abs(st["yaw"]) / (2 * math.pi):.2f} 周)', flush=True)
if lap_rows:
    per = np.array([r[2] for r in lap_rows[1:]]) if len(lap_rows) > 1 else np.array([lap_rows[0][2]])
    ge = np.array([r[4] for r in lap_rows])
    print(f'1 周の時間 平均 {per.mean():.2f} s (ばらつき {per.std():.2f})。向きの差の 1 周あたりの増え方 {np.polyfit([r[0] for r in lap_rows], ge, 1)[0] if len(ge) > 1 else ge[0]:+.2f} 度/周', flush=True)
    with open(f'{S}/circle_{stamp}_laps.csv', 'w') as f:
        f.write('lap,t,lap_s,scan_th_deg,gyro_minus_scan_deg,dx,dy,frac,rms\n')
        for r in lap_rows: f.write(','.join(f'{v:.4f}' if isinstance(v, float) else str(v) for v in r) + '\n')
print(f'記録: {S}/circle_{stamp}.csv', flush=True)
