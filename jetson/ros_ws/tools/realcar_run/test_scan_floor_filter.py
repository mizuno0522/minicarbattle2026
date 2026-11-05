#!/usr/bin/env python3
"""scan_floor_filter の単体試験 (走行ゼロ・ROS 不要)。
コースの壁 (床から 30〜120 mm、規約 p.34) と床を、傾いたスキャン面で光線追跡して LiDAR を合成し、
外周の中心線を 1 周しながら、制動・加速の前のめり / 旋回のロールを足す。
  床の点をどれだけ捨てたか (再現率) と、壁の点を誤って捨てたか (これが 0 でないと不合格) を数える。
usage: python3 test_scan_floor_filter.py [--prior-err-deg 0.5]"""
import sys, math, os, argparse, time
tsteps, tmasks = [], []
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '../../src/minicar_sim/scripts'))
from course import default_course, raycast_multi, WALLS_M
sys.path.insert(0, os.path.join(HERE, '../../src/minicar_fusion/scripts'))
from scan_match import DistanceField
import importlib.util
spec = importlib.util.spec_from_file_location('sff', os.path.join(HERE, 'scan_floor_filter.py'))
src = open(spec.origin, encoding='utf-8').read().split("\ndef load_map_guard")[0]   # ROS 部分は読まない
ns = {}
exec(compile(src.replace('import rclpy', '').replace('from rclpy.node import Node', '')
             .replace('from rclpy.qos import qos_profile_sensor_data', '')
             .replace('from sensor_msgs.msg import LaserScan', '')
             .replace('from std_msgs.msg import Float32MultiArray, Bool', '').replace('from nav_msgs.msg import Odometry', ''), 'sff', 'exec'), ns)
FloorModel = ns['FloorModel']; MapGuard = ns['MapGuard']

ap = argparse.ArgumentParser()
ap.add_argument('--prior-err-deg', type=float, default=0.0, help='較正値 a,b のピッチのずれ')
ap.add_argument('--pitch-amp', type=float, default=2.5, help='制動・加速の前のめり [deg]')
ap.add_argument('--roll-amp', type=float, default=1.5)
ap.add_argument('--seed', type=int, default=1)
ap.add_argument('--pose-err', type=float, default=0.03, help='自己位置の誤差 [m] (地図の壁の保護に使う)')
ap.add_argument('--no-map', action='store_true', help='自己位置なし (protect=None) で回す')
ap.add_argument('--static', action='store_true', help='旧版 (固定の線 a-0.10 より先を全部捨てる) で回す')
ap.add_argument('--local', action='store_true', help='11/4 夜の scan_tilt_filter (静止の傾きで z < 30 mm になる距離より先を捨てる)')
ap.add_argument('--none', action='store_true', help='フィルタなし')
ap.add_argument('--map-tol-fit', type=float, default=0.12)
ap.add_argument('--map-tol-keep', type=float, default=0.06)
o = ap.parse_args()

H, A0, B0 = 0.10, 1.45, -0.66
g0 = np.array([-H / A0, B0 * H / A0])
# ✎ 11/5 実機の今の台 (11/4 夜 実測: 高さ 0.08 m・前下がり約 0.93 度・右下がり約 0.6 度) を env で与える
if os.environ.get('TRUE_H'):
    H = float(os.environ['TRUE_H'])
    g0 = np.array([-math.tan(math.radians(float(os.environ['TRUE_PITCH']))), math.tan(math.radians(float(os.environ.get('TRUE_ROLL', '0'))))])
    A0 = -H / g0[0]; B0 = g0[1] * A0 / H
FH = float(os.environ.get('FILT_H', H))   # フィルタに渡す取付高さ (既定は真値)
if os.environ.get('FILT_A'):              # フィルタの較正値を直接与える (例: ノードの既定 1.55/-0.66/0.10)
    A0f, B0f = float(os.environ['FILT_A']), float(os.environ['FILT_B'])
else:
    A0f, B0f = -FH / g0[0], g0[1] * (-FH / g0[0]) / FH
C = default_course(use_shortcut=False, narrow_divider=True)
W = C.wall_segments()
DF = DistanceField(list(WALLS_M), res=0.02)
ang = np.radians(np.arange(-95, 95.001, 0.25))
rng = np.random.default_rng(o.seed)

# 較正値のずれ (floor_check を取った日と今日で取付が動いた想定)
gpf = np.array([-FH / A0f, B0f * FH / A0f]) + [-math.radians(o.prior_err_deg), 0.0]
a_p = -FH / gpf[0]; b_p = gpf[1] * a_p / FH
fm = FloorModel(a=a_p, b=b_p, h=FH)
print(f'真の傾き pitch {math.degrees(-g0[0]):.2f} roll {math.degrees(g0[1]):.2f} h {H} / フィルタ a {a_p:.3f} b {b_p:.3f} h {FH}')
MG = MapGuard(DF, list(WALLS_M), tol_fit=o.map_tol_fit, tol_keep=o.map_tol_keep)

ctr = C.center
step = 0.05                       # 2 m/s・40 Hz
s_all = np.arange(0, C.total_length, step)
pos = np.stack([np.interp(s_all, C.cum_len, ctr[:, 0]), np.interp(s_all, C.cum_len, ctr[:, 1])], 1)
yaw = np.unwrap(np.arctan2(np.gradient(pos[:, 1]), np.gradient(pos[:, 0])))
curv = np.gradient(yaw) / step
T = np.arange(len(s_all)) / 40.0
# 前のめり: 制動 (正) と加速 (負) を 1.6 s 周期で、さらに段差の衝撃を 0.15 s ずつ散らす
pitch = math.radians(o.pitch_amp) * np.sin(2 * math.pi * T / 1.6)
for k in rng.choice(len(T), 12, replace=False):
    pitch[k:k + 6] += math.radians(1.5) * np.exp(-np.arange(len(pitch[k:k + 6])) / 2.0)
roll = np.clip(curv * 0.5, -1, 1) * math.radians(o.roll_amp)

tot = dict(floor=0, floor_drop=0, wall=0, wall_drop=0, wall_drop_near=0, ghost=0, ghost0=0, ghost_scans=0, pose_bad=0, scans=0, ok=0, hold=0)
worst = []
for k in range(len(T)):
    g = g0 + [-pitch[k], roll[k]]
    rw = raycast_multi(W, pos[k, 0], pos[k, 1], yaw[k] + ang, 8.0)
    slope = g[0] * np.cos(ang) + g[1] * np.sin(ang)
    with np.errstate(divide='ignore'):
        rf = np.where(slope < 0, -H / slope, np.inf)
    zw = H + slope * rw
    is_wall = (rw < rf) & (zw >= 0.03) & (zw <= 0.12)
    is_floor = ~is_wall & np.isfinite(rf) & (rf < 6.0)
    r = np.full(ang.size, np.inf)
    r[is_wall] = rw[is_wall]; r[is_floor] = rf[is_floor]
    r = r + rng.normal(0, 0.01, r.size)
    near = keep = None
    if not o.no_map:
        e = rng.normal(0, 1, 2); e *= o.pose_err / max(1e-9, np.hypot(*e))   # 誤差の大きさは pose_err ちょうど
        px, py, pyaw = pos[k, 0] + e[0], pos[k, 1] + e[1], yaw[k] + rng.normal(0, math.radians(1))
        _t1 = time.perf_counter(); near, keep = MG.masks(r, ang, px, py, pyaw); tmasks.append(time.perf_counter() - _t1)
    if o.none:
        drop = np.zeros(ang.size, bool); st = 0
    elif o.local:     # scan_tilt_filter.py と同じ式 (傾きは較正値 gpf、margin 0)
        sl = -(gpf[0] * np.cos(ang) + gpf[1] * np.sin(ang))
        with np.errstate(divide='ignore', invalid='ignore'):
            dcut = np.where(sl > 1e-6, (FH - 0.03) / sl, np.inf)
            drop = np.isfinite(r) & (r > dcut); st = 3
    elif o.static:      # floor_check.py --apply と同じ: 静止時の線から 0.10 m 手前で切る
        with np.errstate(invalid='ignore'):
            drop = np.isfinite(r) & (r * np.cos(ang) > (a_p - 0.10) + b_p * r * np.sin(ang)); st = 3
    else:
        _t0 = time.perf_counter(); drop, st, _, _ = fm.step(r, ang, T[k], near, keep); tsteps.append(time.perf_counter() - _t0)
    tot['scans'] += 1; tot['ok'] += st == 1; tot['hold'] += st in (2, 3)
    tot['floor'] += is_floor.sum(); tot['floor_drop'] += (drop & is_floor).sum()
    # 残った床の点のうち、本当の壁から 0.15 m 以上離れたもの = 走路の中に立つ偽の壁 (制御に効く)
    with np.errstate(invalid='ignore'):
        dt_ = DF.lookup(pos[k, 0] + r * np.cos(yaw[k] + ang), pos[k, 1] + r * np.sin(yaw[k] + ang))
    ghost = is_floor & ~drop & (dt_ > 0.15)
    tot['ghost'] += ghost.sum(); tot['ghost0'] += (is_floor & (dt_ > 0.15)).sum()
    tot['ghost_scans'] += ghost.sum() >= 3
    tot['wall'] += is_wall.sum(); wd = drop & is_wall
    tot['wall_drop'] += wd.sum(); tot['wall_drop_near'] += (wd & (r < 1.5)).sum()
    if wd.any():
        worst.append((T[k], int(wd.sum()), float(r[wd].min()), float(zw[wd].min())))

# 旧版 (固定の線、その先を全部捨てる) との比較
print(f"{'旧版 (固定の線) / ' if o.static else ''}{'自己位置なし' if o.no_map else f'自己位置の誤差 {o.pose_err:.2f} m'} / 較正のずれ {o.prior_err_deg:+.1f} deg / 前のめり ±{o.pitch_amp} deg / ロール ±{o.roll_amp} deg / {tot['scans']} スキャン")
print(f"  床を当てた {tot['ok']} / 保持 {tot['hold']} / 当てられず {tot['scans'] - tot['ok'] - tot['hold']}")
print(f"  床の点: {tot['floor']} 点中 {tot['floor_drop']} 点を捨てた ({100 * tot['floor_drop'] / max(1, tot['floor']):.1f} %)")
print(f"  走路の中の床の点 (壁から 0.15 m 超): {tot['ghost0']} 点 → 残り {tot['ghost']} 点 / 3 点以上残ったスキャン {tot['ghost_scans']}")
print(f"  壁の点: {tot['wall']} 点中 {tot['wall_drop']} 点を誤って捨てた (1.5 m 以内 {tot['wall_drop_near']} 点)")
if worst:
    w = sorted(worst, key=lambda q: q[2])[:5]
    for t, n, rmin, zmin in w:
        print(f"    t={t:6.2f}s  {n} 点  最短 {rmin:.2f} m  その点の実際の高さ {zmin * 1000:.0f} mm")
ok = tot['wall_drop_near'] == 0 and tot['ghost'] <= 0.10 * tot['ghost0']   # 壁を消さないのが第一、偽の壁は 9 割消せればよい
if tsteps:
    ts = np.array(tsteps) * 1e3; tm = np.array(tmasks) * 1e3 if tmasks else np.zeros(1)
    print(f'  処理時間 step 中央 {np.median(ts):.2f} / p95 {np.percentile(ts, 95):.2f} / 最大 {ts.max():.2f} ms、masks 中央 {np.median(tm):.2f} / p95 {np.percentile(tm, 95):.2f} ms')
print('判定:', '合格' if ok else '★不合格')
sys.exit(0 if ok else 1)