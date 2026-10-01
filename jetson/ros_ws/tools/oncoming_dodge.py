#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
向かってくる車 (逆走) をよけられるか: 他車の速度を正しく渡すか、止まった車と仮定するかの比較 (N5)。

幅 1.40 m の直線路 (壁 y = ±0.70) を自車が 2.0 m/s で走り、正面から 1.5 m/s で来る車を
mppi_core.solve() だけでよける。他車の予測 (rivals の vx) を実際の -1.5 にする場合と、
止まった車 (0) と見る場合 (= 速さの推定を 0 で切っていた従来) を比べる。
回り込み中の設定 (コリドーを広げ、横誤差の重みを 0.4 倍、σ_steer 0.16、寄せ先を空きの側へ)
は mppi_controller の avoid_* と同じ。

  python3 tools/oncoming_dodge.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'minicar_control', 'scripts'))
import mppi_core  # noqa: E402

RES = 0.05
HALF_W = 0.70


def body_sdf(x, y, psi):
    xs = np.arange(-0.5, 3.0, RES)
    ys = np.arange(-1.5, 1.5, RES)
    gx, gy = np.meshgrid(xs + RES / 2, ys + RES / 2, indexing='ij')
    yw = y + gx * math.sin(psi) + gy * math.cos(psi)
    return dict(dist=np.maximum(0.0, HALF_W - np.abs(yw)), x0=float(xs[0]),
                y0=float(ys[0]), res=RES)


def run(v_rival_assumed, v_rival_true=-1.5, v_own=2.0, offset=0.35, seed=0,
        x_rival0=3.5, steps=240, dt=1 / 30.0):
    p = dict(corridor_half_m=0.55, w_cte=mppi_core.DEFAULT_PARAMS['w_cte'] * 0.4,
             w_head=mppi_core.DEFAULT_PARAMS['w_head'] * 0.4, sigma_steer=0.16)
    x = y = psi = 0.0
    v, steer = v_own, 0.0
    xr = x_rival0
    u_nom = None
    dmin = 1e9
    contact_rel = None
    L = 0.21
    for k in range(steps):
        c, s = math.cos(psi), math.sin(psi)
        # 他車を車体座標へ。実際の動きは v_rival_true、ソルバへ渡す速度は v_rival_assumed
        dx, dy = xr - x, 0.0 - y
        bx, by = c * dx + s * dy, -s * dx + c * dy
        rv = dict(x=bx, y=by, yaw=math.pi - psi if False else 0.0 - psi,
                  vx=v_rival_assumed * c, vy=-v_rival_assumed * s,
                  half_len=0.125, radius=0.11)
        ref = [(0.1 * i * c + (-y) * -s if False else 0.0, 0.0) for i in range(2)]
        # 参照線: 世界の y=0 の直線を車体座標へ
        ref = []
        for i in range(40):
            wx = x + 0.1 * i
            ddx, ddy = wx - x, 0.0 - y
            ref.append((c * ddx + s * ddy, -s * ddx + c * ddy))
        res = mppi_core.solve((steer, v), ref, body_sdf(x, y, psi), params=p,
                              u_nom=u_nom, rivals=[rv], lateral_offset=offset
                              if offset is not None else 0.0,
                              v_target=v_own, seed=seed * 1000 + k)
        u_nom = res.u_nom
        steer += (res.steer_rad - steer) * min(1.0, dt / 0.06)
        v += max(-6.5 * dt, min(2.4 * dt, (res.speed_mps - v) / 0.35 * dt))
        psi += v * math.tan(steer) / L * dt
        x += v * math.cos(psi) * dt
        y += v * math.sin(psi) * dt
        xr += v_rival_true * dt
        # 3 ディスクと他車カプセルの距離
        cap = dict(x=xr, y=0.0, yaw=0.0, half_len=0.125, radius=0.11)
        for off in (0.0, 0.14, 0.28):
            d = float(mppi_core.capsule_distance(np.array([x + off * math.cos(psi)]),
                                                 np.array([y + off * math.sin(psi)]),
                                                 cap)[0]) - 0.095
            dmin = min(dmin, d)
            if d <= 0.0 and contact_rel is None:
                contact_rel = v - v_rival_true
        wall = HALF_W - abs(y)
        if xr < x - 1.0:
            break
    return dmin, contact_rel, abs(y)


if __name__ == '__main__':
    print('向かってくる車 1.5 m/s・自車 2.0 m/s・幅 1.40 m (車体表面の最小の隙間 [m]、負 = 接触)')
    for name, va in (('止まった車と仮定 (従来)', 0.0), ('向かってくる速度を渡す (新)', -1.5)):
        rs = [run(va, seed=s) for s in range(8)]
        n_c = sum(1 for r in rs if r[1] is not None)
        print(f'  {name:<26} 接触 {n_c}/8  最小の隙間 中央 {np.median([r[0] for r in rs]):+.3f}'
              f'  最悪 {min(r[0] for r in rs):+.3f}  最大の横ずれ {max(r[2] for r in rs):.2f} m')
