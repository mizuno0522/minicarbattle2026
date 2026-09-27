#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""速度プロファイル推定器 (G0 ①。走行ゼロ・ミリ秒で回る点質量のサロゲート)。

参照線 (route.yaml) の曲率から、各点の速度上限 √(a_y·R) × 路面係数 を出し、
前向きに a_acc・後ろ向きに a_dec で頭打ちにして (forward–backward)、Σds/v をラップタイムにする。
設計記録「計画」タブ G0: 使う前に既知の走行で sim との順位が合うことを確かめる (相関が取れなければ
ラインの採否は sim bench で決める)。過渡 (切り返し・FF の加速中の半径膨らみ) は知らない。

  python3 tools/speed_profile.py                                  # 現行 route.yaml、sim 相当の a_acc/a_dec
  python3 tools/speed_profile.py --route scratchpad/routes/route_s1.yaml scratchpad/routes/route_s12.yaml
  python3 tools/speed_profile.py --preset calc                    # 軸荷重・重心の計算値 (a_acc 3.7 / a_dec 6.0)
  python3 tools/speed_profile.py --json out.json --csv out.csv    # v(s) と律速区間を残す

律速区間の R_min: 各コーナーの「v_max で走った場合との時間差」を出し、失う時間の大きい順に
累積 80 % に入るコーナーの最小半径。全周の最小半径ではない (計画タブの判定はこちら)。
PP 幾何上限 (√(8R·0.195) − 0.55)/0.26 と摩擦上限 √(a_y·R) の比較も各コーナーに添える。
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(WS, 'src', 'minicar_sim', 'scripts'))
import course  # noqa: E402

ROUTE_YAML = os.path.join(WS, 'src', 'minicar_planning', 'config', 'route.yaml')
PLANNING_YAML = os.path.join(WS, 'src', 'minicar_planning', 'config', 'planning.yaml')

# a_acc / a_dec のプリセット [m/s²]
#   sim : sim.yaml の motor_force_n 6.0 / vehicle_mass_kg 2.5 = 2.4 (モーター律速)、減速は planning.yaml の decel 2.5
#   calc: 設計記録 G0 ② の仮の数字 (前軸比 0.55・h 0.06・μ 0.85) → a_acc ≈ 3.7、a_dec ≈ 6.0
#   ledger: 設計記録の a_x,pure 5.00 (加速) / 2.5 (減速)
PRESETS = dict(sim=(2.4, 2.5), calc=(3.7, 6.0), ledger=(5.0, 2.5))
ZONE_FACTOR_KEY = dict(MU_LOW='f_low_mu', MU_HIGH='f_high_mu', ROUGH='f_rough', SLOPE='f_slope', LIGHT='f_light')
CTE_Q5 = 0.195          # Q5 の追従誤差の合格線 [m]
V_INFEASIBLE = 0.4      # 車の曲率上限を超える区間の速度 [m/s] (舵が足りず滑る/擦る扱い)
PP_LOOKAHEAD = (0.55, 0.26)   # path_follow_controller: lookahead_m + lookahead_speed_gain · v


def load_route(path, name='shortcut'):
    with open(path) as f:
        d = yaml.safe_load(f)
    pts = np.asarray(d[name]['waypoints'], dtype=np.float64)
    if np.hypot(*(pts[0] - pts[-1])) < 1e-6:
        pts = pts[:-1]
    return pts


def resample_closed(pts, ds):
    """閉ループを等間隔 ds に取り直す。"""
    nxt = np.roll(pts, -1, axis=0)
    seg = np.hypot(*(nxt - pts).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    L = s[-1]
    n = max(int(round(L / ds)), 8)
    sq = np.linspace(0.0, L, n, endpoint=False)
    closed = np.vstack([pts, pts[:1]])
    x = np.interp(sq, s, closed[:, 0])
    y = np.interp(sq, s, closed[:, 1])
    return np.stack([x, y], axis=1), sq, L


def curvature(pts, ds, window_m):
    """接線角の差分から曲率。窓 window_m の移動平均で滑らかにする (閉ループ)。"""
    nxt = np.roll(pts, -1, axis=0)
    prv = np.roll(pts, 1, axis=0)
    t = nxt - prv
    th = np.unwrap(np.arctan2(t[:, 1], t[:, 0]))
    k = (np.roll(th, -1) - np.roll(th, 1)) / (2.0 * ds)
    k[0] = (th[1] - (th[-1] - 2 * math.pi)) / (2.0 * ds) if abs(th[1] - th[-1]) > math.pi else (th[1] - th[-1]) / (2.0 * ds)
    k[-1] = k[0]
    w = max(int(round(window_m / ds)) | 1, 1)
    if w > 1:
        pad = w // 2
        kk = np.concatenate([k[-pad:], k, k[:pad]])
        k = np.convolve(kk, np.ones(w) / w, mode='valid')
    return k


def ray_dist(walls, o, d, max_range=3.0):
    a = walls[:, :2]
    e = walls[:, 2:] - a
    den = d[0] * e[:, 1] - d[1] * e[:, 0]
    ok = np.abs(den) > 1e-12
    ao = a - o
    t = np.where(ok, (ao[:, 0] * e[:, 1] - ao[:, 1] * e[:, 0]) / np.where(ok, den, 1.0), np.inf)
    u = np.where(ok, (ao[:, 0] * d[1] - ao[:, 1] * d[0]) / np.where(ok, den, 1.0), -1.0)
    hit = ok & (t > 0.0) & (u >= 0.0) & (u <= 1.0)
    return float(min(np.where(hit, t, np.inf).min(), max_range))


def corridor(pts, walls):
    nxt = np.roll(pts, -1, axis=0)
    prv = np.roll(pts, 1, axis=0)
    t = nxt - prv
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    n = np.stack([-t[:, 1], t[:, 0]], axis=1)
    dl = np.array([ray_dist(walls, p, +nn) for p, nn in zip(pts, n)])
    dr = np.array([ray_dist(walls, p, -nn) for p, nn in zip(pts, n)])
    return dl, dr


def zone_factors(pts, dl, dr, params, narrow_width_m=1.0):
    """planning.yaml の路面係数 (mppi_controller 節) を各点に当てる。⑤狭い道は通路幅で判定。"""
    f = np.ones(len(pts))
    zones = []
    for i, (x, y) in enumerate(pts):
        z = course.surface_at(x, y) or ''
        if dl[i] + dr[i] < narrow_width_m:
            z = 'NARROW'
            f[i] = params.get('f_narrow', 1.0)
        elif z in ZONE_FACTOR_KEY:
            f[i] = params.get(ZONE_FACTOR_KEY[z], 1.0)
        zones.append(z)
    return f, zones


def _accel_cap(v, a_acc, tau, v_lim_here):
    """1 歩で出せる加速度。tau > 0 なら一次遅れ: 目標 (v_lim) との差に比例して
    a = min(a_acc, (v_lim − v)/tau)。sim の駆動 (accel_time_constant 0.35 s) と同じ形で、
    目標に近づくほど加速が鈍る ── 「モーター力を上げてもタイムが動かない」(報告書 §5) の要因。"""
    if tau <= 0.0:
        return a_acc
    return max(0.0, min(a_acc, (v_lim_here - v) / tau))


def forward_backward(v_lim, ds, a_acc, a_dec, v0=None, rounds=2, tau=0.0):
    """閉ループ。v0 を与えると発進 (index 0 から v0) を含む 1 周ぶんを返す。tau は縦の一次遅れ [s]。"""
    n = len(v_lim)
    v = v_lim.copy()
    for _ in range(rounds):
        for i in range(n):                       # forward
            j = (i + 1) % n
            a = _accel_cap(v[i], a_acc, tau, v_lim[j])
            v[j] = min(v[j], math.sqrt(v[i] ** 2 + 2.0 * a * ds))
        for i in range(n - 1, -1, -1):           # backward
            j = (i + 1) % n
            v[i] = min(v[i], math.sqrt(v[j] ** 2 + 2.0 * a_dec * ds))
    if v0 is None:
        return v
    vs = v.copy()
    vs[0] = min(vs[0], v0)
    for i in range(n - 1):
        a = _accel_cap(vs[i], a_acc, tau, v_lim[i + 1])
        vs[i + 1] = min(vs[i + 1], math.sqrt(vs[i] ** 2 + 2.0 * a * ds))
    return vs


def lap_time(v, ds):
    vm = np.maximum(v, 0.05)
    # 台形則 (区間の平均速度で割る)
    vpair = 0.5 * (vm + np.roll(vm, -1))
    return float((ds / vpair).sum())


def pp_geometric_limit(R, cte=CTE_Q5):
    """Pure Pursuit の幾何上限 (設計記録 M1): 追従誤差 ≤ cte になる速度 (√(8R·cte) − L0)/gain。"""
    return max((math.sqrt(8.0 * R * cte) - PP_LOOKAHEAD[0]) / PP_LOOKAHEAD[1], 0.0)


def find_corners(s, k, v, v_free, ds, R_max=1.5, min_gap_m=0.35):
    """|κ| の局所最大 (R < R_max) をコーナーとして拾い、時間損失を付ける。"""
    ak = np.abs(k)
    n = len(k)
    cand = [i for i in range(n) if ak[i] > 1.0 / R_max and ak[i] >= ak[(i - 1) % n] and ak[i] >= ak[(i + 1) % n]]
    corners = []
    for i in cand:
        if corners and (s[i] - corners[-1]['i_s']) < min_gap_m:
            if ak[i] > ak[corners[-1]['i']]:
                corners[-1] = dict(i=i, i_s=float(s[i]))
            continue
        corners.append(dict(i=i, i_s=float(s[i])))
    # 影響区間: コーナー間の中点で分ける
    idx = [c['i'] for c in corners]
    out = []
    for m, c in enumerate(corners):
        i0 = idx[m - 1] if m > 0 else idx[-1] - n
        i1 = idx[(m + 1) % len(idx)] if m + 1 < len(idx) else idx[0] + n
        a = (i0 + c['i']) // 2
        b = (c['i'] + i1) // 2
        rng = [(j % n) for j in range(a, b)]
        vm = np.maximum(v[rng], 0.05)
        loss = float((ds / vm).sum() - (ds / np.maximum(v_free[rng], 0.05)).sum())
        R = 1.0 / ak[c['i']]
        out.append(dict(s=round(float(s[c['i']]), 2), x=None, y=None, R=round(R, 3),
                        v_apex=round(float(v[c['i']]), 2),
                        v_friction=round(float(v_free[c['i']]), 2),
                        v_pp_geom=round(pp_geometric_limit(R), 2),
                        t_loss_s=round(loss, 3)))
    return out


def analyze(route_path, a_acc, a_dec, ay, v_max, params, ds=0.05, window_m=0.30, v_start=0.0, tau=0.0, kmax=0.0):
    pts0 = load_route(route_path)
    pts, s, L = resample_closed(pts0, ds)
    k = curvature(pts, ds, window_m)
    walls = np.asarray(course.WALLS_M, dtype=np.float64)
    dl, dr = corridor(pts, walls)
    f, zones = zone_factors(pts, dl, dr, params)
    v_lim = np.minimum(v_max, np.sqrt(ay / np.maximum(np.abs(k), 1e-6))) * f
    # 車の曲率上限 (TT-02 は 1/0.58 = 1.74)。超える区間は舵が足りないので這う速度に落とす
    over = (np.abs(k) > kmax) if kmax > 0.0 else np.zeros(len(k), bool)
    if over.any():
        v_lim = np.where(over, np.minimum(v_lim, V_INFEASIBLE), v_lim)
    v = forward_backward(v_lim, ds, a_acc, a_dec, tau=tau)
    v_first = forward_backward(v_lim, ds, a_acc, a_dec, v0=v_start, tau=tau)
    t_lap = lap_time(v, ds)
    t_first = lap_time(v_first, ds)
    # 損失の基準: 曲率が無ければ出せる速度 (v_max × 路面係数)
    v_free = v_max * f
    corners = find_corners(s, k, v, v_free, ds)
    for c in corners:
        c['v_friction'] = round(float(math.sqrt(ay * c['R'])), 2)
        i = int(round(c['s'] / ds)) % len(pts)
        c['x'], c['y'] = round(float(pts[i, 0]), 2), round(float(pts[i, 1]), 2)
        c['zone'] = zones[i]
        c['w_corridor'] = round(float(dl[i] + dr[i]), 2)
    # 律速区間: 損失の大きい順に累積 80 %
    tot = sum(c['t_loss_s'] for c in corners) or 1e-9
    acc = 0.0
    limiting = []
    for c in sorted(corners, key=lambda c: -c['t_loss_s']):
        limiting.append(c)
        acc += c['t_loss_s']
        if acc >= 0.8 * tot:
            break
    R_min_lim = min(c['R'] for c in limiting) if limiting else float('nan')
    return dict(route=route_path, L=round(L, 2), n=len(pts), lap_s=round(t_lap, 2),
                first_lap_s=round(t_first, 2), three_laps_s=round(t_first + 2 * t_lap, 2),
                v_mean=round(float(L / t_lap), 2), v_max_reached=round(float(v.max()), 2),
                R_min_all=round(float(1.0 / np.abs(k).max()), 3), R_min_limiting=round(R_min_lim, 3),
                k_max=round(float(np.abs(k).max()), 3), over_kmax_m=round(float(over.sum() * ds), 2),
                corners=corners, limiting=[c['s'] for c in limiting],
                _s=s, _v=v, _k=k, _zones=zones, _f=f, _w=dl + dr)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--route', nargs='*', default=[ROUTE_YAML])
    ap.add_argument('--preset', choices=sorted(PRESETS), default='sim')
    ap.add_argument('--aacc', type=float)
    ap.add_argument('--adec', type=float)
    ap.add_argument('--ay', type=float)
    ap.add_argument('--vmax', type=float)
    ap.add_argument('--ds', type=float, default=0.05)
    ap.add_argument('--window', type=float, default=0.30, help='曲率の平滑化窓 [m]')
    ap.add_argument('--tau', type=float, default=0.0, help='縦の一次遅れ [s] (sim の accel_time_constant は 0.35)')
    ap.add_argument('--kmax', type=float, default=0.0, help='車の曲率上限 [1/m] (TT-02 1.74・M-05 2.13)。超える区間は 0.4 m/s')
    ap.add_argument('--json', default='')
    ap.add_argument('--csv', default='', help='v(s) を書く (ルートが 1 本のとき)')
    ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args()

    with open(PLANNING_YAML) as f:
        params = yaml.safe_load(f)['mppi_controller']['ros__parameters']
    a_acc, a_dec = PRESETS[a.preset]
    a_acc = a.aacc if a.aacc is not None else a_acc
    a_dec = a.adec if a.adec is not None else a_dec
    ay = a.ay if a.ay is not None else float(params['ay_limit'])
    v_max = a.vmax if a.vmax is not None else float(params['v_max'])
    v_start = float(params.get('v_start', 0.7))

    results = []
    for rp in a.route:
        r = analyze(rp, a_acc, a_dec, ay, v_max, params, ds=a.ds, window_m=a.window, v_start=v_start, tau=a.tau, kmax=a.kmax)
        results.append(r)
        if not a.quiet:
            print(f"\n=== {os.path.relpath(rp, WS)}  (a_y {ay} / a_acc {a_acc} / a_dec {a_dec} / v_max {v_max}) ===")
            print(f"  1 周 {r['L']} m  ラップ {r['lap_s']} s (平均 {r['v_mean']} m/s, 最高 {r['v_max_reached']} m/s)  "
                  f"発進含む 3 周 {r['three_laps_s']} s")
            print(f"  κmax {r['k_max']} 1/m 上限超え {r['over_kmax_m']} m ／ " if a.kmax > 0 else '', end='')
            print(f"  R_min 全周 {r['R_min_all']} m ／ 律速区間 {r['R_min_limiting']} m  "
                  f"(損失の累積 80 % に入るコーナー s = {r['limiting']})")
            print(f"  {'s[m]':>6} {'(x,y)':>14} {'zone':>8} {'w':>5} {'R':>6} {'v_apex':>6} {'v_μ':>6} {'v_PP':>6} {'loss':>6}  律速")
            for c in sorted(r['corners'], key=lambda c: c['s']):
                lim = 'PP幾何' if c['v_pp_geom'] < c['v_friction'] else '摩擦'
                mark = '★' if c['s'] in r['limiting'] else ''
                print(f"  {c['s']:6.2f} ({c['x']:5.2f},{c['y']:5.2f}) {c['zone']:>8} {c['w_corridor']:5.2f} {c['R']:6.3f} "
                      f"{c['v_apex']:6.2f} {c['v_friction']:6.2f} {c['v_pp_geom']:6.2f} {c['t_loss_s']:6.3f}  {lim} {mark}")
    if len(results) > 1 and not a.quiet:
        print('\n=== 順位 (推定ラップの速い順) ===')
        for r in sorted(results, key=lambda r: r['lap_s']):
            print(f"  {r['lap_s']:6.2f} s  3周 {r['three_laps_s']:6.2f} s  R_min(律速) {r['R_min_limiting']:5.3f}  {os.path.relpath(r['route'], WS)}")
    if a.csv and len(results) == 1:
        r = results[0]
        with open(a.csv, 'w') as f:
            f.write('s,v,kappa,zone,factor,width\n')
            for s, v, k, z, ff, w in zip(r['_s'], r['_v'], r['_k'], r['_zones'], r['_f'], r['_w']):
                f.write(f'{s:.3f},{v:.3f},{k:.4f},{z},{ff:.2f},{w:.3f}\n')
    if a.json:
        with open(a.json, 'w') as f:
            json.dump([{k: v for k, v in r.items() if not k.startswith('_')} for r in results],
                      f, ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
