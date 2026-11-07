#!/usr/bin/env python3
"""往復: 5 m 進む → 180 度ターン (半径 R) → 5 m 戻る → 180 度ターン → 出発点で止まる (2026-11-05)。前進のみ・後退なし。
自己位置は LiDAR の照合 (lidar_odom.py、向きはジャイロ)、速度も照合から。地図は使わない。
速度: 直線は --v、ターンは sqrt(ay·R)、手前はブレーキで出せる減速 (shuttle_decel.txt に前回の実測、無ければ 1.0 m/s²) から逆算。
安全: 道の先 (止まれる距離 + 0.5 m) に物 → ブレーキで止めて打ち切り。照合が 0.6 s 以上途切れたら打ち切り。
  ブレーキは 1.0 s 続けたら 0.15 s 中立 (FW は 1.2 s で後退に入る)。止まっていればブレーキを掛けない。
最後に出発時のスキャンと今のスキャンを重ねて、出発点からのずれを出す。
usage: shuttle_run.py [--v 0.6] [--dist 5] [--radius 1.0] [--turn right|left] [--ay 2.0]   (cmd_arbiter は止めておく → shuttle_run.sh)"""
import argparse, math, os, sys, time
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial import cKDTree
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand
S = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, S)
from lidar_odom import LidarOdom
from shuttle_ctrl import make_path, speed_profile, Controller, OFF, GAIN
from no_reverse import NoReverse
NR = NoReverse()

ap = argparse.ArgumentParser()
ap.add_argument('--v', type=float, default=0.6)
ap.add_argument('--dist', type=float, default=5.0)
ap.add_argument('--radius', type=float, default=1.0)
ap.add_argument('--turn', choices=['right', 'left'], default='right')   # 右回りは照合が追えた (左は 11/5 に乱れた)
ap.add_argument('--ay', type=float, default=2.0)                       # ターンの横 G の上限 (m/s²)
ap.add_argument('--decel', type=float, default=None)                   # 計画に使う減速 (m/s²)。省略時は shuttle_decel.txt、無ければ 1.0
ap.add_argument('--max-throttle', type=float, default=None)
ap.add_argument('--dry', action='store_true')                         # 指令を /shuttle_dry_cmd へ (車は動かない。道具の確認用)
ap.add_argument('--dry-time', type=float, default=8.0)
a = ap.parse_args()
if not (0.2 <= a.v <= 3.6): raise SystemExit('★ v は 0.2〜3.6 m/s')
if not (2.0 <= a.dist <= 8.0 and 0.8 <= a.radius <= 2.0 and 0.5 <= a.ay <= 5.0): raise SystemExit('★ dist 2〜8・radius 0.8〜2・ay 0.5〜5')
DF = os.path.join(S, 'shuttle_decel.txt')
DEC = a.decel if a.decel is not None else (float(open(DF).read().split()[0]) if os.path.exists(DF) else 1.0)
DEC = max(0.5, min(4.0, DEC))
TF = os.path.join(S, 'go_stop_trim.txt')
TRIM = float(open(TF).read().split()[0]) if os.path.exists(TF) else -0.06
MAXT = a.max_throttle if a.max_throttle is not None else min(1.0, OFF + 1.5 * a.v / GAIN + 0.05)
P = make_path(a.dist, a.radius, a.turn); VR = speed_profile(P, a.v, a.ay, DEC)
C = Controller(P, VR, trim=TRIM, max_thr=MAXT)

rclpy.init(); n = rclpy.create_node('shuttle_run')
LO = LidarOdom(gate_v=max(1.6, a.v * 1.5 + 0.5), coast_s=1.0)   # 11/5 20:00: 0.5 s では立ち直れず、1.5 s は旋回の録画で見失った → 1.0
st = dict(yaw=0.0, t_wz=None, wz=0.0, scan=None, pts=None, t_scan=0.0, lx=0.0, ly=0.0, lok=False, t_lok=0.0, v=0.0, new=False, use=False, ms=0.0)


def cb_wz(m):
    now = time.monotonic()
    if st['t_wz'] is not None: st['yaw'] += m.data * min(0.05, now - st['t_wz'])
    st['t_wz'] = now; st['wz'] = m.data


def cb_scan(m):
    now = time.monotonic()
    r = np.asarray(m.ranges, float); ang = m.angle_min + np.arange(r.size) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.2) & (r < 30.0)
    st['pts'] = np.column_stack([r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])])
    st['t_scan'] = now; st['new'] = True
    if st['use']:
        c0 = time.perf_counter()
        x, y, ok_ = LO.update_scan(m.ranges, m.angle_min, m.angle_increment, now, st['yaw'], wz=st['wz'], v=st['v'], time_inc=m.time_increment)
        st['ms'] = (time.perf_counter() - c0) * 1e3
        st['lx'], st['ly'], st['lok'] = x, y, ok_
        if ok_: st['t_lok'] = now
        st['v'] = float(np.hypot(*LO.v))


n.create_subscription(Float32, '/imu/yaw_rate', cb_wz, 50)
n.create_subscription(LaserScan, '/scan_raw', cb_scan, qos_profile_sensor_data)
pub = n.create_publisher(DriveCommand, '/shuttle_dry_cmd' if a.dry else '/actuator_cmd', 10)


def send(thr, steer):
    thr = NR.filter(thr)                                  # 後退させない (ブレーキ→中立→マイナスで ESC が後退する)
    m = DriveCommand(); m.source = 'shuttle_run'; m.use_raw_throttle = True
    m.throttle_norm = float(thr); m.steer_norm = float(steer); pub.publish(m)


def spin_for(sec, thr=0.0):
    t = time.monotonic()
    while time.monotonic() - t < sec: send(thr, 0.0); rclpy.spin_once(n, timeout_sec=0.02)


def icp_rigid(ref, src, iters=60):
    tree = cKDTree(ref); th = 0.0; t = np.zeros(2); frac = 0.0; rms = 9.9
    for it in range(iters):
        thr = 0.8 if it < 15 else (0.3 if it < 30 else 0.12)
        c, s = math.cos(th), math.sin(th); A = src @ np.array([[c, s], [-s, c]]) + t
        d, idx = tree.query(A, distance_upper_bound=thr); m = np.isfinite(d); frac = m.mean()
        if m.sum() < 40: return th, t, frac, 9.9
        k = d[m] <= np.quantile(d[m], 0.8); Pp = A[m][k]; Q = ref[idx[m][k]]
        pc, qc = Pp.mean(0), Q.mean(0); H = (Pp - pc).T @ (Q - qc)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1]); c, s = math.cos(dth), math.sin(dth); R = np.array([[c, -s], [s, c]])
        t_new = R @ t + qc - R @ pc; dt_ = float(np.hypot(*(t_new - t))); th += dth; t = t_new
        rms = float(np.sqrt(np.mean(d[m][k] ** 2)))
        if abs(dth) < 1e-5 and dt_ < 1e-4 and it >= 30: break
    return th, t, frac, rms


def obstacle_on_path(x, y, yaw, v):
    """道の先 (止まれる距離 + 0.5 m) に、道から 0.22 m 以内の物があれば、その道のりの距離を返す"""
    look = v * v / (2 * DEC) + 0.5 + 0.3
    i0 = C.i_near; i1 = int(np.searchsorted(P['s'], P['s'][i0] + look))
    if st['pts'] is None or i1 <= i0 + 2: return None
    dx, dy = P['x'][i0:i1:3] - x, P['y'][i0:i1:3] - y
    px = math.cos(yaw) * dx + math.sin(yaw) * dy; py = -math.sin(yaw) * dx + math.cos(yaw) * dy
    ahead = px > 0.25                                          # 車体の先端より先 (LiDAR から 0.25 m)
    if not ahead.any(): return None
    tree = cKDTree(st['pts']); d, idx = tree.query(np.column_stack([px[ahead], py[ahead]]), distance_upper_bound=0.22)
    hit = np.isfinite(d)
    if not hit.any(): return None
    k = int(np.flatnonzero(hit)[0]); st['hit'] = st['pts'][idx[k]]            # 当たった点 (車の座標)
    return float(P['s'][i0:i1:3][ahead][hit][0] - P['s'][i0])


spin_for(1.0)
if time.monotonic() - st['t_scan'] > 0.5: raise SystemExit('★ /scan_raw が来ない')
ref_scan = st['pts'].copy()
# 発進前: 見えている道の全体 (出発時の座標 = 車の座標) に、道から 0.25 m 以内の物が無いか
_d, _i = cKDTree(np.column_stack([P['x'], P['y']])).query(ref_scan)
_bad = (_d < 0.25) & (ref_scan[:, 0] > 0.25)
if _bad.any():
    _k = np.flatnonzero(_bad); _k = _k[np.argsort(P['s'][_i[_k]])][:3]
    raise SystemExit('★ 道の上に物。発進しない: ' + '、'.join(f'前 {ref_scan[j, 0]:.2f}・{"左" if ref_scan[j, 1] > 0 else "右"} {abs(ref_scan[j, 1]):.2f} m (道のり {P["s"][_i[j]]:.1f} m)' for j in _k)
                     + f'\n  道: 前 {a.dist:.1f} m → {a.turn} へ半径 {a.radius:.1f} m のターン (一番外は前 {a.dist + a.radius:.1f} m・{"右" if a.turn == "right" else "左"} {a.radius:.1f} m) → 戻り線は{"右" if a.turn == "right" else "左"} {2 * a.radius:.1f} m')
v_turn = min(a.v, math.sqrt(a.ay * a.radius))
print(f'往復 {a.dist:.1f} m・{a.turn} ターン 半径 {a.radius:.1f} m: 直線 {a.v:.2f}・ターン {v_turn:.2f} m/s (計画の最高 {VR.max():.2f})、'
      f'減速の計画 {DEC:.2f} m/s²、スロットル上限 {MAXT:.2f}、舵の中立のずれ {TRIM:+.3f}。Ctrl-C で止める', flush=True)
stamp = time.strftime('%Y%m%d_%H%M%S') + ('_dry' if a.dry else ''); out = open(f'{S}/shuttle_{stamp}.csv', 'w')
out.write('t,s,x,y,yaw_deg,v,v_ref,thr,steer,cte,ok,why,ms\n')
st['yaw'] = 0.0; LO.reset(); st.update(use=True, lx=0.0, ly=0.0, t_lok=time.monotonic(), v=0.0)
t0 = tp = time.monotonic(); why = '完了'; brake_v = []; vmax = 0.0; cte_max = [0.0, 0.0]
try:
    while True:
        rclpy.spin_once(n, timeout_sec=0.01); now = time.monotonic(); dt = now - tp; tp = now; t = now - t0
        x, y, yaw, v = st['lx'], st['ly'], st['yaw'], st['v']
        if t > 0.5 and now - LO.t_last_good > 1.2: why = '照合が 1.2 s 以上合わない'; break
        C.blind = now - LO.t_last_good > 0.2       # 照合が合っていない間は速度が当てにならない
        if now - st['t_scan'] > 0.3: why = 'スキャンが途絶えた'; break
        if t > 60: why = '時間切れ'; break
        if a.dry and t > a.dry_time: why = '--dry の時間'; break
        if abs(math.degrees(yaw)) > 400: why = '向きが回りすぎ'; break
        ob = obstacle_on_path(x, y, yaw, v) if st['new'] else None
        if ob is not None:
            why = f'道の先 {ob:.2f} m に物'
            c_, s_ = math.cos(yaw), math.sin(yaw); near = st['hit']
            why += f' (車から前 {near[0]:.2f}・左 {near[1]:+.2f} m、出発時の座標で x {x + c_ * near[0] - s_ * near[1]:.2f} y {y + s_ * near[0] + c_ * near[1]:+.2f})'
            break
        thr, steer = C.step(x, y, yaw, v, dt)
        send(thr, steer)
        vmax = max(vmax, v); cte_max[int(P['arc'][C.i_near])] = max(cte_max[int(P['arc'][C.i_near])], abs(C.cte))
        if thr < -0.2 and v > 0.3: brake_v.append((t, v))
        if st['new']:
            st['new'] = False
            out.write(f'{t:.3f},{C.s:.3f},{x:.3f},{y:.3f},{math.degrees(yaw):+.2f},{v:.3f},{C.v_ref:.3f},{thr:+.3f},{steer:+.3f},{C.cte:+.3f},{int(st["lok"])},{LO.why},{st["ms"]:.1f}\n')
        if not a.dry and (C.done() and v < 0.05) or (P['s'][-1] - C.s < 0.3 and v < 0.02 and t > 3): break
except KeyboardInterrupt:
    why = 'Ctrl-C'
finally:
    # 止める: 動いていればブレーキ (最長 1.0 s、止まったら離す)、その後中立
    # 照合が今合っていて (0.2 s 以内) 0.3 m/s を超えるときだけ、速度/1.5 秒 (最長 0.8 s) ブレーキ。
    # 11/5 20:08: 照合を見失った後の古い速度 1.12 を信じて -0.8 を 1 s 出し、ESC が後退した
    if time.monotonic() - LO.t_last_good < 0.2 and st['v'] > 0.3:
        tb = time.monotonic(); tlim = min(0.8, st['v'] / 1.5)
        while time.monotonic() - tb < tlim: send(-0.8, 0.0); rclpy.spin_once(n, timeout_sec=0.01)
    for _ in range(60): send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)
    out.write(f'# 止めた理由: {why}\n'); out.close()
print(f'止めた理由: {why}。{time.monotonic() - t0:.1f} s、最高速 {vmax:.2f} m/s、道からの最大のずれ 直線 {cte_max[0]:.2f}・ターン {cte_max[1]:.2f} m', flush=True)
print(f'照合の自己位置: x {st["lx"]:+.2f} y {st["ly"]:+.2f} m・向き {math.degrees(st["yaw"]):+.1f} 度 (照合の失敗 {LO.n_bad}/{LO.n})', flush=True)
th, tr, frac, rms = icp_rigid(ref_scan, st['pts'])
# ref に重ねる変換 = 出発時の座標での今の車の姿勢
print(f'★ 出発時のスキャンと重ねた出発点からのずれ: 前後 {tr[0]:+.2f}・左右 {tr[1]:+.2f} m・向き {math.degrees(th):+.1f} 度 (一致率 {frac:.2f}・rms {rms:.3f})', flush=True)
if len(brake_v) > 10:
    B = np.array(brake_v); segs = np.split(B, np.flatnonzero(np.diff(B[:, 0]) > 0.1) + 1)
    decs = [-np.polyfit(sg[:, 0], sg[:, 1], 1)[0] for sg in segs if len(sg) > 8 and sg[-1, 0] - sg[0, 0] > 0.25]
    if decs:
        dm = float(np.median(decs)); print(f'ブレーキ中の減速 (実測): {", ".join(f"{d:.2f}" for d in decs)} m/s² → 次の計画に {max(0.5, min(4.0, 0.85 * dm)):.2f} (実測の 85%)', flush=True)
        if a.decel is None and why == '完了' and not a.dry: open(DF, 'w').write(f'{max(0.5, min(4.0, 0.85 * dm)):.3f}\n')
print(f'記録: {S}/shuttle_{stamp}.csv', flush=True)
