#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
コスト分解 (走行ゼロ)。Phase 0 の第一の仕事。

ロールアウト/候補を「追い越し(左右に出る)・減速(前で止まる)・直進」の
3 クラスに分け、項別コストの平均を表にする。見るべきこと:
  - 回避クラスの壁/他車の取り分が、追従の罰を一度でも超えられるか
  - 一度も超えられないなら、その機構は原理的に発動しない

  python3 tools/mppi_cost_decomp.py            # 両方
  python3 tools/mppi_cost_decomp.py --which lp # 現行 local_planner だけ

現行 local_planner (15本弧) の判定線: 重みの誤スケールを 1 件以上
掘り当てる。台帳の仮説は w_clearance / w_reference = 0.064 (15.7:1 で
壁が参照線に負ける)。
"""

import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
WS = os.path.normpath(os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(WS, 'src', 'minicar_planning', 'scripts'))
from mppi_isolated import Track, SpeedProfile  # noqa: E402
import mppi_core  # noqa: E402
import path_search  # noqa: E402

# planning.yaml の現行値 (2026-09-13 時点)
LP_WEIGHTS = dict(w_clearance=0.6000, w_reference=9.3901, w_offset=1.2,
                  w_curvature=0.0300, w_switch=0.5913, w_reach=1.9596,
                  safety_margin_m=0.2270, min_clearance_m=0.1398,
                  min_reach_m=0.35)


def scene(track, s, rival_xy=None):
    x0, y0 = track.point_at(s)
    x1, y1 = track.point_at(s + 0.1)
    yaw = math.atan2(y1 - y0, x1 - x0)
    ref = track.body_reference(x0, y0, yaw, s)
    sdf = track.body_sdf(x0, y0, yaw)
    if rival_xy is not None:
        # 他車を SDF にも占有として描く (local_planner は格子でしか見ない)
        d = sdf['dist']
        gx = int((rival_xy[0] - sdf['x0']) / sdf['res'])
        gy = int((rival_xy[1] - sdf['y0']) / sdf['res'])
        xs, ys = np.meshgrid(np.arange(d.shape[0]), np.arange(d.shape[1]),
                             indexing='ij')
        rr = np.hypot(xs - gx, ys - gy) * sdf['res'] - 0.11
        sdf = dict(sdf, dist=np.minimum(d, np.maximum(rr, 0.0)))
    return ref, sdf, yaw


# ---------------------------------------------------------------------
# A. 現行 local_planner (15本弧) の分解
# ---------------------------------------------------------------------
def decomp_local_planner(track, s, rival_xy):
    ref, sdf, _ = scene(track, s, rival_xy)

    def clearance_at(x, y):
        return float(mppi_core.sdf_lookup(sdf, np.array([x]),
                                          np.array([y]))[0])

    ks = list(np.linspace(-2.12, 2.12, 15))
    best, cands = path_search.plan_arcs(clearance_at, ks, 1.0, LP_WEIGHTS,
                                        reference=ref, prev_curvature=0.0)
    w = LP_WEIGHTS
    rows = []
    for c in cands:
        if not c.feasible:
            rows.append((c.curvature, None))
            continue
        clear_term = w['w_clearance'] * max(
            0.0, w['safety_margin_m'] - c.clearance) / w['safety_margin_m']
        reach_term = w['w_reach'] * max(0.0, (c.length - c.reach) / c.length)
        curv_term = w['w_curvature'] * abs(c.curvature)
        err = 0.0
        for rx, ry in ref:
            err += min(math.hypot(x - rx, y - ry)
                       for x, y in zip(c.xs, c.ys))
        ref_term = w['w_reference'] * err / len(ref)
        sw_term = w['w_switch'] * abs(c.curvature - 0.0)
        rows.append((c.curvature, dict(clear=clear_term, reach=reach_term,
                                       curv=curv_term, ref=ref_term,
                                       switch=sw_term,
                                       clearance_m=c.clearance)))
    print(f'\n=== 現行 local_planner / 15本弧 (s={s:.1f}, 他車={rival_xy}) ===')
    print('  曲率     参照線    壁     reach   switch  curv  | clearance')
    for k, t in rows:
        if t is None:
            print(f'  {k:+.2f}   (不採用: collision)')
            continue
        star = ' ◀ 採用' if best is not None and abs(best.curvature - k) < 1e-9 else ''
        print(f'  {k:+.2f}   {t["ref"]:6.3f}  {t["clear"]:6.3f}  '
              f'{t["reach"]:6.3f}  {t["switch"]:6.3f}  {t["curv"]:5.3f} | '
              f'{t["clearance_m"]:.3f}m{star}')
    feas = [t for _, t in rows if t]
    if feas:
        ratio = LP_WEIGHTS['w_clearance'] / LP_WEIGHTS['w_reference']
        max_clear = max(t['clear'] for t in feas)
        spread_ref = (max(t['ref'] for t in feas)
                      - min(t['ref'] for t in feas))
        print(f'  → w_clearance/w_reference = {ratio:.3f} '
              f'(壁項の最大値 {max_clear:.3f} vs 参照線項の候補間差 '
              f'{spread_ref:.3f})')
        if max_clear < spread_ref * 0.5:
            print('  ★ 誤スケール: 壁の重みは参照線の重みに構造的に負ける。'
                  '回避はコストでは発動せず、hard_min の打ち切りが唯一の安全装置')


# ---------------------------------------------------------------------
# B. MPPI ロールアウトの分解
# ---------------------------------------------------------------------
def decomp_mppi(track, s, rival):
    ref, sdf, _ = scene(track, s)
    prof = SpeedProfile(track)
    res = mppi_core.solve((0.0, 1.2), ref, sdf, rivals=[rival] if rival else None,
                          v_target=prof.horizon(s, 15, 0.10), seed=11,
                          return_details=True)
    det = res.details
    e_end = det['e'][:, -1]
    v_end = det['vs'][:, -1]
    v0 = det['vs'][:, 0]
    cls = np.where(np.abs(e_end) > 0.12,
                   np.where(e_end > 0, 'L:左に出る', 'R:右に出る'),
                   np.where(v_end < v0 - 0.15, 'B:減速', 'S:直進'))
    print(f'\n=== MPPI ロールアウト分解 (s={s:.1f}, 他車={rival}) ===')
    terms = det['terms']
    names = ['cte', 'head', 'v', 'wall', 'obs', 'bound', 'dsteer', 'steer']
    print('  クラス      本数   ' + '  '.join(f'{n:>7s}' for n in names)
          + '     計    重み和')
    for c in ('S:直進', 'B:減速', 'L:左に出る', 'R:右に出る'):
        m = cls == c
        if not m.any():
            print(f'  {c:10s}    0   (候補なし)')
            continue
        sums = [float(terms[n][m].sum(axis=1).mean()) for n in names]
        tot = sum(sums)
        wsum = float(det['weights'][m].sum())
        print(f'  {c:10s} {int(m.sum()):4d}   '
              + '  '.join(f'{v:7.2f}' for v in sums)
              + f'  {tot:7.2f}   {wsum:.3f}')
    print(f'  N_eff={res.n_eff:.1f}  λ_eff={res.diag["lambda_eff"]:.1f}  '
          f'採用: steer={res.steer_rad:+.3f} v={res.speed_mps:.2f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--which', default='both', choices=['both', 'lp', 'mppi'])
    ap.add_argument('--s', type=float, default=5.0)
    a = ap.parse_args()
    track = Track('shortcut')
    rival_xy = (0.9, 0.05)
    if a.which in ('both', 'lp'):
        decomp_local_planner(track, a.s, rival_xy)      # 他車で前が細る場面
        decomp_local_planner(track, a.s, None)          # 単独走行
    if a.which in ('both', 'mppi'):
        decomp_mppi(track, a.s, dict(x=0.9, y=0.05, yaw=0.0, vx=0.3, vy=0.0))
        decomp_mppi(track, a.s, None)


if __name__ == '__main__':
    main()
