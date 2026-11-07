#!/usr/bin/env python3
"""広い場所で「まっすぐ D m 進んで止まる」を繰り返す (2026-11-05、LiDAR の床の写り方を走行中・ブレーキ中に見るため)。
地図は使わない。距離はスロットル → 速度の式 (12×(thr−0.045)、11/4 の sim 合わせ) の時間積分なので目安。★巻き尺で実際の距離を測る。
向きはジャイロの積分で保つ。前の箱 (幅 ±0.30 m・--stop-at m 以内) に物が入ったら強いブレーキで止める (床は今の台で ~3 m より先)。
後退はしない。止まったら中立。次の 1 本はその場から同じ向きへ (戻すのは人が持って)。
usage: go_stop.py [--dist 5] [--throttle 0.13] [--reps 1] [--check]   (cmd_arbiter は止めておく → go_stop.sh)
毎本のあと巻き尺の距離を聞き、速度の式をこちらで直して次の本と次回 (go_stop_gain.txt) に使う。2 本目からは Enter で発進
結果は go_stop_<時刻>.csv (スキャンごと: 時刻・指令・推定の速度と距離・向き・正面の床/物までの距離・前の箱の最短・IMU pitch)"""
import argparse, math, os, time
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand

ap = argparse.ArgumentParser()
ap.add_argument('--dist', type=float, default=5.0)
ap.add_argument('--throttle', type=float, default=0.13)     # 式で 1.0 m/s (旧い式 9× なら 0.77 m/s)
ap.add_argument('--brake', type=float, default=-0.5)
ap.add_argument('--brake-time', type=float, default=0.6)    # ブレーキを掛ける最長 (止まった後も掛け続けない)
ap.add_argument('--reps', type=int, default=1)
ap.add_argument('--pause', type=float, default=4.0)
ap.add_argument('--stop-at', type=float, default=1.5)       # 前の箱にこれより近い物 → 強いブレーキ
ap.add_argument('--gain', type=float, default=None)        # 速度の式の傾き。省略時は前回の実測から直した値 (go_stop_gain.txt)、無ければ 12
ap.add_argument('--check', action='store_true')             # 動かさずに前の様子だけ見る
a = ap.parse_args()
if not (0.0 < a.throttle <= 0.20): raise SystemExit('★ throttle は 0〜0.20 (広い場所の低速だけ)')
if not (-0.8 <= a.brake < 0.0 and 0.1 <= a.brake_time <= 1.0): raise SystemExit('★ brake は -0.8〜0、brake-time は 0.1〜1.0 s')
if not (0.5 <= a.dist <= 8.0 and 1 <= a.reps <= 10): raise SystemExit('★ dist は 0.5〜8 m、reps は 1〜10')
GAIN, OFF, TAU = 12.0, 0.045, 0.35                          # 速度の式と立ち上がりの遅れ (目安)
GF = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'go_stop_gain.txt')
if a.gain is not None: GAIN = a.gain
elif os.path.exists(GF):
    try: GAIN = float(open(GF).read().split()[0])
    except (ValueError, IndexError): pass
if not (4.0 <= GAIN <= 25.0): raise SystemExit(f'★ gain {GAIN} が範囲外 (4〜25)。go_stop_gain.txt を消すか --gain で')
INTERACTIVE = os.isatty(0)


def ask_measured(d_est):
    """巻き尺の距離を聞いて速度の式を直す (計算はこちらで)。直した値は次回の既定にも残す"""
    global GAIN
    if not INTERACTIVE or d_est < 0.3: return
    try: x = input(f'  巻き尺で測った距離 (m) を入れて Enter (測らないなら Enter だけ): ').strip()
    except EOFError: return
    try: X = float(x)
    except ValueError: return
    if not (0.3 <= X <= 20.0): print('  ★ 0.3〜20 m の外なので使わない'); return
    new = GAIN * X / d_est                                   # 実際の方が長い = 実の速度が式より速い
    if not (4.0 <= new <= 25.0): print(f'  ★ 直した値 {new:.1f} が範囲外 (4〜25)。使わない'); return
    print(f'  速度の式を直した: {GAIN:.1f} → {new:.1f} (推定 {d_est:.2f} m / 実測 {X:.2f} m)。次の本・次回から使う', flush=True)
    GAIN = new; open(GF, 'w').write(f'{GAIN:.3f}\n')
S = os.path.dirname(os.path.abspath(__file__))
rclpy.init(); n = rclpy.create_node('go_stop')
st = dict(box=9.9, floor=float('nan'), wz=0.0, pitch=float('nan'), t_scan=0.0, new=False)


def cb(m):
    r = np.asarray(m.ranges, float); ang = m.angle_min + np.arange(r.size) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.15) & (r < 30.0)          # 0.15 m 未満は自車 (L 字の板・ケーブル)
    x, y = r * np.cos(ang), r * np.sin(ang)
    box = ok & (x > 0.0) & (np.abs(y) < 0.30)
    st['box'] = float(np.min(x[box])) if box.any() else 9.9
    f = ok & (np.abs(ang) < math.radians(5))
    st['floor'] = float(np.median(r[f])) if f.sum() >= 5 else float('nan')
    st['t_scan'] = time.monotonic(); st['new'] = True


n.create_subscription(LaserScan, '/scan_raw', cb, qos_profile_sensor_data)   # 床フィルタの前 (床の写り方を見る)
n.create_subscription(Float32, '/imu/yaw_rate', lambda m: st.update(wz=m.data), 20)
n.create_subscription(Float32, '/imu/pitch', lambda m: st.update(pitch=m.data), 20)
pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10)


def send(thr, steer):
    m = DriveCommand(); m.source = 'go_stop'; m.use_raw_throttle = True
    m.throttle_norm = float(thr); m.steer_norm = float(steer); pub.publish(m)


def wait(sec):
    t = time.monotonic()
    while time.monotonic() - t < sec:
        send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)


wait(1.0)
if time.monotonic() - st['t_scan'] > 0.5: print('★ /scan_raw が来ない'); raise SystemExit(2)
print(f'前の箱 (±0.30 m) の最短 {st["box"]:.2f} m、正面 ±5 度 {st["floor"]:.2f} m (床なら今の台で ~4.9 m)、IMU pitch {st["pitch"]}', flush=True)
if a.check: raise SystemExit(0)
stamp = time.strftime('%Y%m%d_%H%M%S'); out = open(f'{S}/go_stop_{stamp}.csv', 'w')
out.write('rep,t,phase,throttle,v_est,d_est,yaw_deg,front5,box,pitch\n')
try:
    for rep in range(1, a.reps + 1):
        v_ss = GAIN * (a.throttle - OFF)
        if rep > 1 and INTERACTIVE:
            try: input(f'  {rep} 本目: 車の前と周りから離れたら Enter で発進 (やめるなら Ctrl-C): ')
            except EOFError: break
        wait(0.5)
        if st['box'] < a.stop_at + 1.0:
            print(f'★ {rep} 本目: 前の箱に物 ({st["box"]:.2f} m)。発進しない'); break
        print(f'{rep}/{a.reps} 本目: スロットル {a.throttle:+.2f} (式で {v_ss:.2f} m/s) で {a.dist:.1f} m → ブレーキ {a.brake:+.2f}', flush=True)
        yaw = v = d = 0.0; strong = False; phase = 'go'; why = '距離'; t0 = tp = time.monotonic(); tb = None
        while True:
            rclpy.spin_once(n, timeout_sec=0.01); now = time.monotonic(); dt = now - tp; tp = now; t = now - t0
            yaw += st['wz'] * dt
            if phase == 'go':
                v += (v_ss - v) * min(1.0, dt / TAU); d += v * dt
                # 止まるまでの分 (式の速度で 0.3 m/s 当たり 0.1 m 程度) を見込んで手前でブレーキ
                if d >= a.dist - 0.25 * v: phase = 'brake'; tb = now
                if st['box'] < a.stop_at: phase = 'brake'; tb = now; why = f'前に物 {st["box"]:.2f} m'
                if abs(yaw) > math.radians(25): phase = 'brake'; tb = now; why = f'向きのずれ {math.degrees(yaw):+.0f} 度'
                if now - st['t_scan'] > 0.3: phase = 'brake'; tb = now; why = 'スキャンが途絶えた'
                if t > a.dist / max(0.3, v_ss) * 2 + 3: phase = 'brake'; tb = now; why = '時間切れ'
            if phase == 'brake':
                strong = strong or st['box'] < a.stop_at        # 一度近いと見たら強いブレーキのまま (光線の揺れで床と壁が入れ替わる)
                thr = -0.8 if strong else a.brake
                if now - tb > a.brake_time: phase = 'done'
            if phase == 'go': thr = a.throttle
            if phase == 'done': break
            send(thr, max(-0.3, min(0.3, -1.5 * yaw)))
            if st['new']:
                st['new'] = False
                out.write(f'{rep},{t:.3f},{phase},{thr:+.2f},{v:.2f},{d:.2f},{math.degrees(yaw):+.1f},{st["floor"]:.3f},{st["box"]:.2f},{st["pitch"]}\n')
        # 中立で惰行が止まるまで見る (記録は続ける)
        t1 = time.monotonic()
        while time.monotonic() - t1 < a.pause:
            send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)
            if st['new']:
                st['new'] = False
                out.write(f'{rep},{time.monotonic() - t0:.3f},stop,+0.00,0,{d:.2f},{math.degrees(yaw):+.1f},{st["floor"]:.3f},{st["box"]:.2f},{st["pitch"]}\n')
        print(f'  止めた理由: {why}。推定 {d:.2f} m (速度の式 {GAIN:.1f})、向きのずれ {math.degrees(yaw):+.1f} 度、前の箱 {st["box"]:.2f} m', flush=True)
        if why != '距離': break
        ask_measured(d)
finally:
    for _ in range(40): send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)
    out.close(); print(f'記録: {S}/go_stop_{stamp}.csv (録画は race.launch の bag にも)')
