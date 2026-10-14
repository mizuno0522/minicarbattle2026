#!/usr/bin/env python3
"""scan_truth.py の出力 (truth_*.npz、LiDAR から出した速度) から sim の車両モデルに入れる特性を出す。
usage: ident_truth.py <truth.npz ...> [--out ident.json]
ident_from_bags.py との違い: 速度に /fusion/odom (スロットルからの見積もりに引かれる) を使わない。"""
import sys, json, math, numpy as np
args = [a for a in sys.argv[1:] if not a.startswith('--')]; out = sys.argv[sys.argv.index('--out') + 1] if '--out' in sys.argv else None
if out in args: args.remove(out)
D = []
for f in args:
    d = np.load(f); t = d['t']
    if len(t) < 200: continue
    V = d['v']; res = np.hypot(d['x'] - d['xs'], d['y'] - d['ys'])
    # 信用できる所: 前後 0.2 s のスキャンの 8 割が平滑化した線から 6 cm 以内
    okf = np.array([np.mean(res[(np.abs(t - ti) <= 0.2)] < 0.06) for ti in t]) >= 0.8
    ok = okf & np.isfinite(V) & (V > -0.5) & (V < 4.2)
    def at(arr, dly): return np.interp(t - dly, t, arr)
    # 前後加速度: 0.3 s の差分 (切れ目をまたがない)
    vp = np.interp(t + 0.15, t, np.nan_to_num(V)); vm = np.interp(t - 0.15, t, np.nan_to_num(V)); a = (vp - vm) / 0.3
    oka = ok & (np.interp(t + 0.15, t, ok.astype(float)) > 0.99) & (np.interp(t - 0.15, t, ok.astype(float)) > 0.99)
    D.append(dict(t=t, v=V, ok=ok, oka=oka, a=a, thr=d['thr'], st=d['steer'], wz=d['wz'], vf=d['v_fus'], x=d['xs'], y=d['ys'], f=f))
cat = lambda k: np.concatenate([d[k] for d in D])
R = {'src': [d['f'] for d in D]}
# --- 見積もりの速度と本当の速度 ---
v, vf, ok = cat('v'), cat('vf'), cat('ok'); m = ok & (v > 0.5)
R['fusion_over_truth'] = round(float(np.sum(vf[m]) / np.sum(v[m])), 3)
print(f'信用できる点 {ok.mean() * 100:.0f}%。融合の速度 / 本当の速度 = {R["fusion_over_truth"]:.2f} (距離の比)')
for lo, hi in ((0.5, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, 2.5), (2.5, 3.0), (3.0, 3.6)):
    k = m & (v >= lo) & (v < hi)
    if k.sum() > 50: print(f'  本当 {lo}-{hi}: 融合 - 本当 中央 {np.median(vf[k] - v[k]):+.2f} (10〜90% {np.percentile(vf[k] - v[k], 10):+.2f}〜{np.percentile(vf[k] - v[k], 90):+.2f}, {k.sum()} 点)')
# --- 舵: 遅れと曲線 ---
lags = []
for d in D:
    k = d['ok'] & (d['v'] > 0.8); kap = d['wz'] / np.maximum(d['v'], 0.5); best = (-1, 0)
    for n in range(0, 16):
        dl = n * 0.02; s = np.interp(d['t'] - dl, d['t'], d['st']); c = np.corrcoef(s[k], kap[k])[0, 1]
        if c > best[0]: best = (c, dl)
    lags.append(best[1]); d['kap'] = kap; d['std'] = np.interp(d['t'] - best[1], d['t'], d['st'])
R['steer_delay_s'] = round(float(np.median(lags)), 3); print(f'舵の遅れ: 中央 {np.median(lags):.2f} s {[round(l, 2) for l in lags]}')
st, kap = cat('std'), cat('kap'); k0 = ok & (v > 0.8) & (v < 3.8); R['steer_curve'] = []
print('舵の指令 → 曲率 [1/m] (中央、25〜75%)。モデル = tan(指令 × 0.42)/0.21')
for lo in np.arange(-0.8, 0.8, 0.1):
    k = k0 & (st >= lo) & (st < lo + 0.1)
    if k.sum() < 40: continue
    c = round(lo + 0.05, 2); med = float(np.median(kap[k])); mod = math.tan(c * 0.42) / 0.21
    R['steer_curve'].append([c, round(med, 3), int(k.sum())]); print(f'  {c:+.2f}: {med:+.2f} ({np.percentile(kap[k], 25):+.2f}〜{np.percentile(kap[k], 75):+.2f})  モデル {mod:+.2f} 比 {med / mod:.2f}  {k.sum()} 点')
# 舵の中立と小さい舵の効き: |指令| < 0.4 で 曲率 = g × (指令 − c0) を当てる。c0 が中立のずれ (+ は左へ指令しないと直進しない)
k = k0 & (np.abs(st) < 0.4)
if k.sum() > 100:
    g, b = np.polyfit(st[k], kap[k], 1); c0 = -b / g
    R['steer_neutral_cmd'] = round(float(c0), 3); R['steer_small_gain'] = round(float(g), 3)
    print(f'舵の中立: 指令 {c0:+.3f} で直進 (曲率 = {g:.2f} × (指令 − 中立))。モデルの傾き {1 / 0.21 * 0.42:.2f}、比 {g / (0.42 / 0.21):.2f}。'
          f'hw_params の steer_center_us を {c0 * 400:+.0f} us 動かすと打ち消せる (steer_left/right_us 1900/1100 のとき)')
# 速度で効きが変わるか (アンダーステア)
print('舵の効き (曲率 / モデル) と速度: 指令 0.3〜0.75 の左右')
for lo, hi in ((0.8, 1.5), (1.5, 2.2), (2.2, 3.0), (3.0, 3.8)):
    for sg, nm in ((1, '左'), (-1, '右')):
        k = ok & (v >= lo) & (v < hi) & (sg * st > 0.3) & (sg * st < 0.75)
        if k.sum() > 40: print(f'  v {lo}-{hi} {nm}: 比 {np.median(kap[k] / (np.tan(st[k] * 0.42) / 0.21)):.2f}  横加速度 中央 {np.median(np.abs(kap[k]) * v[k] ** 2):.1f} ({k.sum()} 点)')
ay = np.abs(cat('wz') * v)[ok & (v > 0.8)]; R['lat_acc'] = {'p50': round(float(np.percentile(ay, 50)), 2), 'p95': round(float(np.percentile(ay, 95)), 2), 'p99': round(float(np.percentile(ay, 99)), 2)}
print('横加速度 (本当の速度 × ヨーレート):', R['lat_acc'])
# --- 前後: スロットル・速度 → 加速度 ---
a, oka, wz = cat('a'), cat('oka'), cat('wz'); thr = np.concatenate([np.interp(d['t'] - 0.08, d['t'], d['thr']) for d in D])
ks = oka & (np.abs(wz) < 0.6) & (v > 0.3); R['accel_table'] = []; R['brake_table'] = []
print('スロットル × 速度 → 前後加速度 [m/s2] (ほぼ直進、中央値 / 点数)')
vb = ((0.3, 1.0), (1.0, 1.7), (1.7, 2.4), (2.4, 3.0), (3.0, 3.8))
print('        ' + '  '.join(f'v {lo}-{hi}' for lo, hi in vb))
for lo in (-1.0, -0.7, -0.4, -0.15, -0.03, 0.03, 0.10, 0.18, 0.26, 0.34, 0.42):
    hi = {-1.0: -0.7, -0.7: -0.4, -0.4: -0.15, -0.15: -0.03, -0.03: 0.03, 0.03: 0.10, 0.10: 0.18, 0.18: 0.26, 0.26: 0.34, 0.34: 0.42, 0.42: 0.60}[lo]; row = []
    for vlo, vhi in vb:
        k = ks & (thr >= lo) & (thr < hi) & (v >= vlo) & (v < vhi)
        row.append((float(np.median(a[k])), int(k.sum())) if k.sum() >= 15 else None)
        if row[-1]: (R['accel_table'] if lo >= -0.03 else R['brake_table']).append([round((lo + hi) / 2, 3), round((vlo + vhi) / 2, 2), round(row[-1][0], 2), row[-1][1]])
    print(f'  {lo:+.2f}〜{hi:+.2f}: ' + '  '.join(f'{r[0]:+5.2f}/{r[1]:<4d}' if r else '    -     ' for r in row))
# 当てはめ: 前進 a = min(a_max, (G (thr - off) - v) / tau)、惰行・ブレーキ a = -(c0 + c1 v + b |thr|)
from scipy.optimize import least_squares
kf = ks & (thr > 0.05)
def fa(p, th, vv): return np.minimum(p[3], (p[0] * (th - p[1]) - vv) / p[2])
r = least_squares(lambda p: fa(p, thr[kf], v[kf]) - a[kf], [9.0, 0.07, 0.6, 2.0], loss='soft_l1', f_scale=0.8, bounds=([3, 0.0, 0.1, 0.5], [20, 0.15, 3.0, 8.0]))
R['fwd_fit'] = dict(gain=round(r.x[0], 2), offset=round(r.x[1], 3), tau=round(r.x[2], 2), a_max=round(r.x[3], 2), n=int(kf.sum()))
print(f'前進の当てはめ: 目標速度 = {r.x[0]:.2f} × (スロットル - {r.x[1]:.3f})、時定数 {r.x[2]:.2f} s、加速の上限 {r.x[3]:.2f} m/s2  ({kf.sum()} 点、残差の中央 {np.median(np.abs(r.fun)):.2f})')
kb = ks & (thr < 0.02)
A = np.column_stack([np.ones(kb.sum()), v[kb], np.maximum(0, -thr[kb])]); rb = least_squares(lambda p: A @ p + a[kb], [0.5, 0.1, 2.0], loss='soft_l1', f_scale=0.8)
R['brake_fit'] = dict(c0=round(rb.x[0], 2), c1=round(rb.x[1], 2), b=round(rb.x[2], 2), n=int(kb.sum()))
print(f'惰行・ブレーキの当てはめ: 減速度 = {rb.x[0]:.2f} + {rb.x[1]:.2f} × 速度 + {rb.x[2]:.2f} × ブレーキの強さ  ({kb.sum()} 点、残差の中央 {np.median(np.abs(rb.fun)):.2f})')
if out: json.dump(R, open(out, 'w'), ensure_ascii=False, indent=1); print('→', out)
