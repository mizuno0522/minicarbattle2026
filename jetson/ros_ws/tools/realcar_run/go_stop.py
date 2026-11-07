#!/usr/bin/env python3
"""広い場所で「まっすぐ D m 進んで止まる」を繰り返す (2026-11-05、LiDAR の床の写り方を走行中・ブレーキ中に見るため)。
地図は使わない。★11/5 夜から距離・横ずれ・向きは LiDAR のスキャン照合 (lidar_odom.py、出発時のスキャンが基準) で測る。
  (式の積分は実速度が本ごとに 0.56〜0.75 m/s と変わり合わなかった。照合は録画 5 本で巻き尺 3.48→3.48 m・3.80→3.98 m)
  照合が途切れた間だけ照合で出した速度 (無ければ式 12×(thr−0.045)) で埋める。旧版は go_stop_formula_1105.py
舵は 1.5 m 先の線 (出発時の向きの直線) を狙う追従 + 積分 (11/5: 中立が左寄りで比例だけでは左へ +2〜3 度・横 +0.17 m 残った)。
  積分で分かった中立のずれは go_stop_trim.txt に残して次の本・次回の初期値にする。前の箱 (幅 ±0.30 m・--stop-at m 以内) に物が入ったら強いブレーキで止める (床は今の台で ~3 m より先)。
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
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_odom import LidarOdom
from no_reverse import NoReverse
NR = NoReverse()

ap = argparse.ArgumentParser()
ap.add_argument('--dist', type=float, default=5.0)
ap.add_argument('--throttle', type=float, default=0.13)     # 式で 1.0 m/s (旧い式 9× なら 0.77 m/s)
ap.add_argument('--brake', type=float, default=-0.8)          # 11/5 19 時: -0.5 は減速 0.7〜0.8 m/s² しか出ず惰性で流れた
ap.add_argument('--brake-time', type=float, default=1.0)    # ブレーキを掛ける最長。照合で止まったと分かればそこで離す。FW は 1.2 s 続くと後退に入るので 1.0 まで
ap.add_argument('--reps', type=int, default=1)
ap.add_argument('--pause', type=float, default=4.0)
ap.add_argument('--stop-at', type=float, default=1.5)       # 前の箱にこれより近い物 → 強いブレーキ
ap.add_argument('--gain', type=float, default=None)        # 速度の式の傾き。省略時は前回の実測から直した値 (go_stop_gain.txt)、無ければ 12
ap.add_argument('--trim', type=float, default=None)        # 舵の中立のずれ (steer_norm、+ 左)。省略時は go_stop_trim.txt、無ければ -0.06
ap.add_argument('--no-lidar', action='store_true')          # 照合を使わず式の積分 (旧の動き)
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
TF = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'go_stop_trim.txt')
TRIM = -0.06                                                # 11/5 録画 5 本: 直進に要った舵 -0.03〜-0.08 (+2〜3 度残り)
if a.trim is not None: TRIM = a.trim
elif os.path.exists(TF):
    try: TRIM = float(open(TF).read().split()[0])
    except (ValueError, IndexError): pass
if not (-0.15 <= TRIM <= 0.15): raise SystemExit(f'★ trim {TRIM} が範囲外 (±0.15)。go_stop_trim.txt を消すか --trim で')
L_LOOK, CURV_PER_STEER, KI, I_MAX = 1.5, 1.39, 0.25, 0.12   # 舵いっぱいで半径 0.72 m (10/28)
STOP_K = 0.6                                                # 止まるまでの距離 ≒ 0.6×速度² (11/5 19 時 実機 0.18/0.29/0.51 m @0.60/0.72/0.91 m/s、ブレーキ -0.5)


def ask_measured(d_est, lidar_ok=False):
    """巻き尺の距離を聞く。照合が効いた本は照合と比べて表示だけ (式は照合の速度で直す)。照合なしなら式を直す"""
    global GAIN
    if not INTERACTIVE or d_est < 0.3: return
    try: x = input(f'  巻き尺で測った距離 (m) を入れて Enter (測らないなら Enter だけ): ').strip()
    except EOFError: return
    try: X = float(x)
    except ValueError: return
    if not (0.3 <= X <= 20.0): print('  ★ 0.3〜20 m の外なので使わない'); return
    if lidar_ok:
        print(f'  巻き尺 {X:.2f} m / LiDAR {d_est:.2f} m (差 {d_est - X:+.2f} m)', flush=True); return
    new = GAIN * X / d_est                                   # 実際の方が長い = 実の速度が式より速い
    if not (4.0 <= new <= 25.0): print(f'  ★ 直した値 {new:.1f} が範囲外 (4〜25)。使わない'); return
    print(f'  速度の式を直した: {GAIN:.1f} → {new:.1f} (推定 {d_est:.2f} m / 実測 {X:.2f} m)。次の本・次回から使う', flush=True)
    GAIN = new; open(GF, 'w').write(f'{GAIN:.3f}\n')
S = os.path.dirname(os.path.abspath(__file__))
rclpy.init(); n = rclpy.create_node('go_stop')
st = dict(box=9.9, floor=float('nan'), wz=0.0, pitch=float('nan'), t_scan=0.0, new=False,
          lx=0.0, ly=0.0, lok=False, t_lok=0.0, lv=float('nan'), icp_ms=0.0, yaw_g=0.0, t_wz=None)
LO = LidarOdom(); USE_L = [False]   # 走っている本の間だけ照合する


def cb(m):
    r = np.asarray(m.ranges, float); ang = m.angle_min + np.arange(r.size) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.15) & (r < 30.0)          # 0.15 m 未満は自車 (L 字の板・ケーブル)
    x, y = r * np.cos(ang), r * np.sin(ang)
    box = ok & (x > 0.0) & (np.abs(y) < 0.30)
    st['box'] = float(np.min(x[box])) if box.any() else 9.9
    f = ok & (np.abs(ang) < math.radians(5))
    st['floor'] = float(np.median(r[f])) if f.sum() >= 5 else float('nan')
    now = time.monotonic(); st['t_scan'] = now; st['new'] = True
    if USE_L[0] and not a.no_lidar:
        c0 = time.perf_counter(); px = st['lx']
        x_, y_, ok_ = LO.update_scan(m.ranges, m.angle_min, m.angle_increment, now, st['yaw_g'])
        st['icp_ms'] = (time.perf_counter() - c0) * 1e3
        if ok_:
            if st['lok'] and now - st['t_lok'] < 0.2:
                vi = (x_ - px) / max(1e-3, now - st['t_lok'])
                st['lv'] = vi if not math.isfinite(st['lv']) else 0.8 * st['lv'] + 0.2 * vi
            st.update(lx=x_, ly=y_, t_lok=now)
        st['lok'] = ok_


n.create_subscription(LaserScan, '/scan_raw', cb, qos_profile_sensor_data)   # 床フィルタの前 (床の写り方を見る)
def cb_wz(m):
    now = time.monotonic()
    if st['t_wz'] is not None: st['yaw_g'] += m.data * min(0.05, now - st['t_wz'])   # 出発からの向き (照合と舵の両方が使う)
    st['t_wz'] = now; st['wz'] = m.data


n.create_subscription(Float32, '/imu/yaw_rate', cb_wz, 50)
n.create_subscription(Float32, '/imu/pitch', lambda m: st.update(pitch=m.data), 20)
pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10)


def send(thr, steer):
    thr = NR.filter(thr)                                  # 後退させない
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
out.write('rep,t,phase,throttle,v_est,d_est,yaw_deg,front5,box,pitch,steer,lidar_ok,lx,ly,why,icp_ms,integ\n')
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
        LO.reset(); st.update(lx=0.0, ly=0.0, lok=False, t_lok=0.0, lv=float('nan'), yaw_g=0.0); USE_L[0] = True
        integ = 0.0; lat = 0.0; n_ok = 0; n_all = 0; d_brake = None; t_rel = None; l_degen = False; t_slow = None
        while True:
            rclpy.spin_once(n, timeout_sec=0.01); now = time.monotonic(); dt = now - tp; tp = now; t = now - t0
            yaw = st['yaw_g']
            lidar_live = (not a.no_lidar) and not l_degen and st['t_lok'] > 0 and now - st['t_lok'] < 0.6
            v += ((v_ss if phase == 'go' else 0.0) - v) * min(1.0, dt / TAU)
            vl = st['lv'] if (math.isfinite(st['lv']) and not l_degen and not a.no_lidar) else v
            if lidar_live:
                d = st['lx'] + vl * (now - st['t_lok']); lat = st['ly']   # 照合が途切れた間は照合の速度で埋める
            elif phase == 'go':
                d += vl * dt
            if phase == 'go' and not a.no_lidar and not l_degen and t > 1.5:
                # 照合の速度が式の半分未満が 0.6 s 続いたら照合が効いていない (平行な壁の通路など) → この本は式で
                if math.isfinite(st['lv']) and st['lv'] < 0.5 * v_ss:
                    t_slow = t_slow or now
                    if now - t_slow > 0.6:
                        l_degen = True; print(f'  ★ 照合の速度 {st["lv"]:.2f} m/s が式 {v_ss:.2f} の半分未満 → この本は式の積分で', flush=True)
                else: t_slow = None
            if phase == 'go':
                # 止まるまでの分 (式の速度で 0.3 m/s 当たり 0.1 m 程度) を見込んで手前でブレーキ
                if d >= a.dist - STOP_K * max(0.0, vl) ** 2: phase = 'brake'; tb = now; d_brake = d; v_brake = vl
                if st['box'] < a.stop_at: phase = 'brake'; tb = now; why = f'前に物 {st["box"]:.2f} m'
                if abs(yaw) > math.radians(25): phase = 'brake'; tb = now; why = f'向きのずれ {math.degrees(yaw):+.0f} 度'
                if now - st['t_scan'] > 0.3: phase = 'brake'; tb = now; why = 'スキャンが途絶えた'
                if t > a.dist / max(0.3, v_ss) * 2 + 3: phase = 'brake'; tb = now; why = '時間切れ'
            if phase == 'brake':
                strong = strong or st['box'] < a.stop_at        # 一度近いと見たら強いブレーキのまま (光線の揺れで床と壁が入れ替わる)
                thr = -0.8 if strong else a.brake
                stopped = (not a.no_lidar and not l_degen and now - st['t_lok'] < 0.15 and math.isfinite(st['lv']) and st['lv'] < 0.05)
                if now - tb > a.brake_time or (now - tb > 0.2 and stopped): phase = 'done'; t_rel = now - tb
            if phase == 'go': thr = a.throttle
            if phase == 'done': break
            # 出発時の向きの直線へ戻す: 1.5 m 先を狙う追従 + 積分 (中立のずれ) + 持ち越しの中立
            alpha = -(yaw + math.atan2(lat, L_LOOK))
            if phase == 'go' and t > 1.0: integ = max(-I_MAX, min(I_MAX, integ + KI * alpha * dt))
            steer = max(-0.3, min(0.3, TRIM + integ + 2 * math.sin(alpha) / L_LOOK / CURV_PER_STEER))
            send(thr, steer)
            if st['new']:
                st['new'] = False
                n_all += 1; n_ok += bool(st['lok'])
                out.write(f'{rep},{t:.3f},{phase},{thr:+.2f},{v:.2f},{d:.2f},{math.degrees(yaw):+.1f},{st["floor"]:.3f},{st["box"]:.2f},{st["pitch"]},'
                          f'{steer:+.3f},{int(st["lok"])},{st["lx"]:.3f},{st["ly"]:.3f},{LO.why},{st["icp_ms"]:.1f},{integ:+.3f}\n')
        # 中立で惰行が止まるまで見る (記録は続ける)
        t1 = time.monotonic()
        while time.monotonic() - t1 < a.pause:
            send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)
            if st['new']:
                st['new'] = False
                if not a.no_lidar and not l_degen and st['lok'] and time.monotonic() - t1 < 2.5: d, lat = st['lx'], st['ly']   # 惰行の分も照合で (持ち上げる前まで)
                out.write(f'{rep},{time.monotonic() - t0:.3f},stop,+0.00,0,{d:.2f},{math.degrees(yaw):+.1f},{st["floor"]:.3f},{st["box"]:.2f},{st["pitch"]},'
                          f'0,{int(st["lok"])},{st["lx"]:.3f},{st["ly"]:.3f},{LO.why},{st["icp_ms"]:.1f},{integ:+.3f}\n')
        USE_L[0] = False
        lidar_ok = (not a.no_lidar) and not l_degen and n_all > 0 and n_ok / n_all > 0.5
        src = f'LiDAR (照合の成功 {n_ok}/{n_all})' if lidar_ok else f'★式の積分 (照合の成功 {n_ok}/{n_all}・速度の式 {GAIN:.1f})'
        print(f'  止めた理由: {why}。進んだ距離 {d:.2f} m [{src}]、横ずれ {lat:+.2f} m (左+)、向きのずれ {math.degrees(yaw):+.1f} 度、'
              f'前の箱 {st["box"]:.2f} m', flush=True)
        if d_brake is not None: print(f'  ブレーキ {d_brake:.2f} m → 止まるまで {d - d_brake:.2f} m (見込み {STOP_K}×速度² {v_brake:.2f} = {STOP_K * v_brake ** 2:.2f} m)、ブレーキ {a.brake:+.1f} を {t_rel if t_rel is not None else 0:.2f} s', flush=True)
        if t > 3.0 and abs(integ) > 0.005:                      # 中立のずれを持ち越す (積分の 7 割)
            new = max(-0.15, min(0.15, TRIM + 0.7 * integ))
            print(f'  舵の中立のずれ: {TRIM:+.3f} → {new:+.3f} (steer_norm、+ 左。PWM で約 {new * 252:+.0f} us)。次の本・次回から使う', flush=True)
            TRIM = new
            if a.trim is None: open(TF, 'w').write(f'{TRIM:.4f}\n')   # --trim 指定 (sim の試験など) では残さない
        if why != '距離': break
        ask_measured(d, lidar_ok)
finally:
    for _ in range(40): send(0.0, 0.0); rclpy.spin_once(n, timeout_sec=0.02)
    out.close(); print(f'記録: {S}/go_stop_{stamp}.csv (録画は race.launch の bag にも)')
