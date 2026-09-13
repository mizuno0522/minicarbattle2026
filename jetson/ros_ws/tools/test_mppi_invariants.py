#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
不変量試験 5 件 (検証の規律)。「破れたら欠陥だと言える性質」を書く。

  1. 回転     : コース全体を回転させても車体座標の入力は同じ → 出力一致
  2. 鏡映     : 参照・壁・雑音を左右反転 → 操舵が符号反転で一致
  3. 平行移動 : コースを平行移動しても出力一致 (world 座標の混入検出)
  4. 継ぎ目   : 参照線の s=0 をまたいでも追従誤差が連続
  5. 縮退     : 他車を空にすると決勝構成と予選構成の出力が bit-exact 一致

おまけの陽性対照: 他車カプセルを正面に置くと他車項が実際に立ち、
横オフセットを与えると操舵が寄る (「効いていない機構」の検出)。

  python3 tools/test_mppi_invariants.py
"""

import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from mppi_isolated import Track, GRID_NX, GRID_NY, GRID_RES, GRID_X0, GRID_Y0  # noqa: E402
import mppi_core  # noqa: E402

FAILED = []


def check(name, ok, detail=''):
    mark = 'PASS' if ok else 'FAIL'
    print(f'  [{mark}] {name}' + (f'  {detail}' if detail else ''))
    if not ok:
        FAILED.append(name)


def solve_at(track, s, seed=7, noise=None, rivals=None, offset=0.0,
             v=1.2, params=None):
    x0, y0 = track.point_at(s)
    x1, y1 = track.point_at(s + 0.1)
    yaw = math.atan2(y1 - y0, x1 - x0)
    ref = track.body_reference(x0, y0, yaw, s)
    sdf = track.body_sdf(x0, y0, yaw)
    return mppi_core.solve((0.0, v), ref, sdf, params=params,
                           rivals=rivals, lateral_offset=offset,
                           v_target=1.2, seed=seed, noise=noise)


def main():
    base = Track('shortcut')
    S_PROBES = (2.0, 5.0, 8.5, 16.0, 24.0)

    # ---------------- 1. 回転 ----------------
    print('不変量 1 / 回転 (world/body 座標の混在検出)')
    for th in (0.7, 2.1):
        rot = Track('shortcut', rotate_rad=th)
        ok = True
        worst = 0.0
        for s in S_PROBES:
            a = solve_at(base, s)
            b = solve_at(rot, s)
            d = abs(a.steer_rad - b.steer_rad) + abs(a.speed_mps - b.speed_mps)
            worst = max(worst, d)
            ok = ok and d < 1e-2
        check(f'回転 θ={th}', ok, f'最大差 {worst:.2e}')

    # ---------------- 2. 鏡映 ----------------
    print('不変量 2 / 鏡映 (コストの左右非対称の検出)')
    # 合成の対称シーン: まっすぐな廊下 + 緩い左/右カーブの参照
    def corridor_sdf(mirror=False):
        free = np.ones((GRID_NX, GRID_NY), np.uint8)
        j_l = int((0.30 - GRID_Y0) / GRID_RES)
        j_r = int((-0.30 - GRID_Y0) / GRID_RES)
        free[:, j_l] = 0
        free[:, j_r] = 0
        import cv2
        pad = np.zeros((GRID_NX + 2, GRID_NY + 2), np.uint8)
        pad[1:-1, 1:-1] = free
        dist = cv2.distanceTransform(pad, cv2.DIST_L2, 3)[1:-1, 1:-1]
        d = np.asarray(dist, np.float64) * GRID_RES
        if mirror:
            d = d[:, ::-1].copy()
        return dict(dist=d, x0=GRID_X0, y0=-(GRID_NY * GRID_RES + GRID_Y0),
                    res=GRID_RES) if mirror else \
            dict(dist=d, x0=GRID_X0, y0=GRID_Y0, res=GRID_RES)

    rng = np.random.Generator(np.random.PCG64(123))
    noise = rng.normal(0.0, 0.1, (96, 15, 2))
    noise[0] = 0.0
    ref_l = [(0.15 * i, 0.02 * (0.15 * i) ** 2) for i in range(17)]
    ref_r = [(x, -y) for x, y in ref_l]
    noise_m = noise.copy()
    noise_m[:, :, 0] = -noise_m[:, :, 0]
    a = mppi_core.solve((0.0, 1.0), ref_l, corridor_sdf(), v_target=1.2,
                        noise=noise)
    b = mppi_core.solve((0.0, 1.0), ref_r, corridor_sdf(mirror=True),
                        v_target=1.2, noise=noise_m)
    d = abs(a.steer_rad + b.steer_rad) + abs(a.speed_mps - b.speed_mps)
    check('鏡映 (合成シーン)', d < 1e-9, f'差 {d:.2e}')

    # ---------------- 3. 平行移動 ----------------
    print('不変量 3 / 平行移動 (絶対位置への依存の検出)')
    sh = Track('shortcut', shift_xy=(13.7, -6.3))
    ok = True
    worst = 0.0
    riv = [dict(x=0.9, y=0.05, yaw=0.0, vx=0.4, vy=0.0)]
    for s in S_PROBES:
        a = solve_at(base, s, rivals=riv)
        b = solve_at(sh, s, rivals=riv)
        d = abs(a.steer_rad - b.steer_rad) + abs(a.speed_mps - b.speed_mps)
        worst = max(worst, d)
        ok = ok and d < 1e-2
    check('平行移動 (他車つき)', ok, f'最大差 {worst:.2e}')

    # ---------------- 4. 継ぎ目 ----------------
    print('不変量 4 / 継ぎ目 (s=0 をまたぐ参照の連続性)')
    worst = 0.0
    prev = None
    for ds in np.arange(-0.5, 0.5, 0.05):
        s = (base.total + ds) % base.total
        x0, y0 = base.point_at(s)
        x1, y1 = base.point_at(s + 0.1)
        yaw = math.atan2(y1 - y0, x1 - x0)
        ref = mppi_core.ref_arrays(base.body_reference(x0, y0, yaw, s))
        e, dpsi = mppi_core.ref_errors(np.array([0.3]), np.array([0.0]),
                                       np.array([0.0]), ref)
        if prev is not None:
            worst = max(worst, abs(float(e[0]) - prev[0]),
                        abs(float(dpsi[0]) - prev[1]))
        prev = (float(e[0]), float(dpsi[0]))
    check('継ぎ目の連続性', worst < 0.08, f'最大とび {worst:.3f}')

    # ---------------- 5. 縮退 (予選 ≡ 決勝 − 他車) ----------------
    print('不変量 5 / 縮退 (rivals 空 → 予選構成と bit-exact 一致)')
    ok = True
    for s in S_PROBES:
        a = solve_at(base, s, rivals=None, offset=0.0)
        b = solve_at(base, s, rivals=[], offset=0.0)
        same = (a.steer_rad == b.steer_rad and a.speed_mps == b.speed_mps
                and np.array_equal(a.u_nom, b.u_nom))
        ok = ok and same
    check('rivals=[] と rivals=None が bit-exact', ok)

    # 決定性 (Q3): 同一 seed 2 回で bit-exact
    a = solve_at(base, 5.0, seed=42)
    b = solve_at(base, 5.0, seed=42)
    check('同一 seed で bit-exact (Q3)',
          a.steer_rad == b.steer_rad and np.array_equal(a.u_nom, b.u_nom))

    # ---------------- 陽性対照 ----------------
    print('陽性対照 (機構が実際に発火するか)')
    riv = [dict(x=0.6, y=0.0, yaw=0.0, vx=0.0, vy=0.0)]
    b = solve_at(base, 5.0, rivals=riv)
    check('他車項が立つ (obs_active > 0)', b.diag['obs_active'] > 0,
          f"obs_active={b.diag['obs_active']}")
    # 減速の主担当は上流の v_target (free_ahead 制約)。速度サンプルは
    # v_target 中心 ±σ しか探索しないので、持続制動を他車項の選別だけで
    # 作ることは設計上できない (役割分担: M5)。ここでは
    # ① 上流制約を通した v_target に従うこと、② 他車項が接触方向の
    # 加速を選ばないこと (指令 ≤ 制約 + σ) を確認する。
    import numpy as _np
    d_free = 0.6 - 0.35
    v_cap = min(1.2, math.sqrt(2.0 * 2.5 * max(0.0, d_free)))
    x0, y0 = base.point_at(5.0)
    x1, y1 = base.point_at(5.1)
    yaw = math.atan2(y1 - y0, x1 - x0)
    ref5 = base.body_reference(x0, y0, yaw, 5.0)
    sdf5 = base.body_sdf(x0, y0, yaw)
    bb = mppi_core.solve((0.0, 1.2), ref5, sdf5, rivals=riv,
                         v_target=_np.full(15, v_cap), seed=7)
    check('free_ahead 制約込みで減速指令になる',
          bb.speed_mps < 1.2 - 0.05 and bb.speed_mps <= v_cap + 0.16,
          f'v_cap={v_cap:.2f} → 指令 {bb.speed_mps:.2f} m/s')
    # 横に半分ずれた他車からは離れる側へ舵が出る (回避の発火)
    riv_l = [dict(x=0.9, y=0.12, yaw=0.0, vx=0.0, vy=0.0)]
    s0 = solve_at(base, 2.0)
    s1 = solve_at(base, 2.0, rivals=riv_l)
    check('左寄りの他車から右へ避ける', s1.steer_rad < s0.steer_rad - 0.005,
          f'{s0.steer_rad:+.3f} → {s1.steer_rad:+.3f} rad')
    c = solve_at(base, 2.0, offset=+0.15)
    d0 = solve_at(base, 2.0, offset=0.0)
    check('横オフセットで舵が寄る (+左)', c.steer_rad > d0.steer_rad + 0.005,
          f'{d0.steer_rad:+.3f} → {c.steer_rad:+.3f} rad')

    print()
    if FAILED:
        print(f'✗ {len(FAILED)} 件失敗: {FAILED}')
        sys.exit(1)
    print('✓ 全試験合格')


if __name__ == '__main__':
    main()
