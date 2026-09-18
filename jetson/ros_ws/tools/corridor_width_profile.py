#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
通路幅プロファイルの机上計算 (台帳 S0 の残項目。走行ゼロで出す)。

参照線 (minicar_planning/config/route.yaml) の各点から左右の法線方向に
レイを飛ばし、実コースの壁 (minicar_sim/scripts/course.py の WALLS_M、
レギュレーション p.24 の 39 線分) までの距離を測る。

出すもの (ルート shortcut / outer × 予選・決勝 (⑤仕切りあり。△3 p.30-31 で予選も設置) /
        nodivider (仕切りなし。比較用)):
  - 各点の 左余裕 dl / 右余裕 dr / 通路幅 w = dl + dr / 参照線の中心ずれ (dl−dr)/2
  - 「w ≥ しきい値」の区間が全周の何 % か (台帳の 0.705 m と、他車幅ぶんを
    足した値の両方)
  - 幅が狭い連続区間の弧長範囲と最小幅 (ギミック名つき)
  - 参照線の片側余裕 min(dl, dr) の最小値と p10 (Q5 の内訳の材料)
  - CSV (scratchpad/corridor_width_<route>_<mode>.csv)

使い方:
  python3 tools/corridor_width_profile.py            # 全組合せ
  python3 tools/corridor_width_profile.py --route shortcut --mode qualify --csv out.csv
"""

import argparse
import os
import sys

import numpy as np
import yaml

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(WS, 'src', 'minicar_sim', 'scripts'))
import course  # noqa: E402

ROUTE_YAML = os.path.join(WS, 'src', 'minicar_planning', 'config', 'route.yaml')
MAX_RANGE = 3.0
# 台帳: 追い越し必要幅 0.705 m (= 実効安全距離 0.365 × 2 − 補正)。
# 他車の車体幅 (M-05 ≈ 0.19 m) が横に居る前提なら、通路にはその分も要る。
W_PASS = 0.705
W_OPP = 0.19


def load_route(name):
    with open(ROUTE_YAML) as f:
        d = yaml.safe_load(f)
    pts = np.asarray(d[name]['waypoints'], dtype=np.float64)
    # 閉ループ: 末尾と先頭が同じ点なら片方を落とす
    if np.hypot(*(pts[0] - pts[-1])) < 1e-6:
        pts = pts[:-1]
    return pts


def geometry(pts):
    """弧長 s、単位接線 t、左法線 n (+左)。閉ループの中央差分。"""
    nxt = np.roll(pts, -1, axis=0)
    prv = np.roll(pts, 1, axis=0)
    seg = np.hypot(*(nxt - pts).T)
    s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    t = nxt - prv
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    n = np.stack([-t[:, 1], t[:, 0]], axis=1)      # 左法線
    return s, float(seg.sum()), t, n


def ray_dist(walls, o, d, max_range=MAX_RANGE):
    """点 o から方向 d (単位) に飛ばしたレイが最初に当たる壁までの距離。"""
    a = walls[:, :2]
    e = walls[:, 2:] - a
    den = d[0] * e[:, 1] - d[1] * e[:, 0]
    ok = np.abs(den) > 1e-12
    ao = a - o
    t = np.where(ok, (ao[:, 0] * e[:, 1] - ao[:, 1] * e[:, 0]) / np.where(ok, den, 1.0), np.inf)
    u = np.where(ok, (ao[:, 0] * d[1] - ao[:, 1] * d[0]) / np.where(ok, den, 1.0), -1.0)
    hit = ok & (t > 0.0) & (u >= 0.0) & (u <= 1.0)
    t = np.where(hit, t, np.inf)
    return float(min(t.min(), max_range))


def zone_at(x, y):
    for name, x0, y0, x1, y1 in course.GIMMICK_AREAS:
        if x0 <= x <= x1 and y0 <= y <= y1:
            return name
    return ''


def profile(route, mode):
    pts = load_route(route)
    s, L, t, n = geometry(pts)
    walls = [w for i, w in enumerate(course.WALLS_M)
             if mode != 'nodivider' or i != course.NARROW_DIVIDER_INDEX]
    walls = np.asarray(walls, dtype=np.float64)
    dl = np.array([ray_dist(walls, p, +nn) for p, nn in zip(pts, n)])
    dr = np.array([ray_dist(walls, p, -nn) for p, nn in zip(pts, n)])
    zones = [zone_at(x, y) for x, y in pts]
    return dict(route=route, mode=mode, pts=pts, s=s, L=L, dl=dl, dr=dr,
                w=dl + dr, off=(dl - dr) / 2.0, zones=zones)


def runs_below(s, w, L, thr):
    """w < thr の連続区間 [(s0, s1, wmin, i0, i1)] (閉ループの継ぎ目も結合)。"""
    below = w < thr
    if not below.any():
        return []
    n = len(w)
    # 先頭が区間の途中なら開始位置を回す
    start = 0
    if below[0] and below[-1]:
        start = int(np.argmax(~below))
        if not (~below).any():
            return [(0.0, L, float(w.min()), 0, n - 1)]
    out = []
    i = start
    cnt = 0
    while cnt < n:
        if below[i]:
            j = i
            wmin = w[i]
            k = 1
            while below[(j + 1) % n] and k < n:
                j = (j + 1) % n
                wmin = min(wmin, w[j])
                k += 1
            out.append((float(s[i]), float(s[j]), float(wmin), i, j))
            cnt += k
            i = (j + 1) % n
        else:
            i = (i + 1) % n
            cnt += 1
    return out


def summarize(pr):
    s, w, L, dl, dr = pr['s'], pr['w'], pr['L'], pr['dl'], pr['dr']
    side = np.minimum(dl, dr)
    seg = np.diff(np.concatenate([s, [L]]))
    frac = lambda thr: float(seg[w >= thr].sum() / L * 100.0)  # noqa: E731
    print(f"\n=== ルート {pr['route']} / {pr['mode']} "
          f"({'⑤仕切りなし' if pr['mode'] == 'nodivider' else '⑤仕切りあり'}) "
          f"── 参照線 {len(w)} 点・1周 {L:.2f} m ===")
    print(f"  通路幅 w: min {w.min():.3f} / p10 {np.percentile(w, 10):.3f} / "
          f"中央値 {np.median(w):.3f} / max {w.max():.3f} m")
    print(f"  w ≥ {W_PASS:.3f} m (追い越し必要幅) の区間: {frac(W_PASS):.1f} % of 1周")
    print(f"  w ≥ {W_PASS + W_OPP:.3f} m (＋他車幅 {W_OPP}) の区間: {frac(W_PASS + W_OPP):.1f} %")
    print(f"  w ≥ 1.20 m の区間: {frac(1.20):.1f} %   w ≥ 1.35 m: {frac(1.35):.1f} %")
    print(f"  参照線の片側余裕 min(dl,dr): min {side.min():.3f} / p10 "
          f"{np.percentile(side, 10):.3f} / 中央値 {np.median(side):.3f} m "
          f"(route.yaml のコリドー半幅 0.300 との比較用)")
    print(f"  参照線の中心ずれ (dl−dr)/2: |max| {np.abs(pr['off']).max():.3f} m")
    for thr, label in ((W_PASS + W_OPP, '追い越し不可 (w < 0.895)'),
                       (1.20, '狭め (w < 1.20)')):
        rs = runs_below(s, w, L, thr)
        if not rs:
            print(f"  {label}: なし")
            continue
        print(f"  {label}: {len(rs)} 区間")
        for s0, s1, wmin, i0, i1 in rs:
            length = (s1 - s0) % L
            z = sorted({pr['zones'][k % len(w)] for k in
                        range(i0, i0 + int(((i1 - i0) % len(w)) + 1))} - {''})
            x, y = pr['pts'][i0]
            print(f"    s {s0:6.2f} → {s1:6.2f} m ({length:4.2f} m) 最小幅 {wmin:.3f} m "
                  f"@({x:.2f},{y:.2f}) {'/'.join(z) if z else ''}")
    # 片側余裕が Q2 の壁下限 0.123 + 車体半幅を割る点 (参照線そのものが危ない所)
    tight = side < 0.30
    if tight.any():
        rs = runs_below(s, side, L, 0.30)
        print(f"  片側余裕 < 0.300 m (コリドー半幅) の区間: {len(rs)} 区間 / "
              f"合計 {seg[tight].sum():.2f} m")
        for s0, s1, mn, i0, i1 in rs[:12]:
            x, y = pr['pts'][i0]
            print(f"    s {s0:6.2f} → {s1:6.2f} m 最小 {mn:.3f} m @({x:.2f},{y:.2f}) "
                  f"{pr['zones'][i0]}")


def write_csv(pr, path):
    with open(path, 'w') as f:
        f.write('i,s_m,x,y,left_m,right_m,width_m,center_offset_m,zone\n')
        for i in range(len(pr['w'])):
            x, y = pr['pts'][i]
            f.write(f"{i},{pr['s'][i]:.3f},{x:.3f},{y:.3f},{pr['dl'][i]:.3f},"
                    f"{pr['dr'][i]:.3f},{pr['w'][i]:.3f},{pr['off'][i]:.3f},"
                    f"{pr['zones'][i]}\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--route', choices=['shortcut', 'outer', 'all'], default='all')
    ap.add_argument('--mode', choices=['qualify', 'final', 'nodivider', 'all'], default='all')
    ap.add_argument('--csv', default='',
                    help='CSV の出力先 (省略時 scratchpad/corridor_width_<route>_<mode>.csv)')
    a = ap.parse_args()
    routes = ['shortcut', 'outer'] if a.route == 'all' else [a.route]
    # qualify と final は壁が同じ (どちらも仕切りあり) なので、all は片方と仕切りなしの比較を出す
    modes = ['qualify', 'nodivider'] if a.mode == 'all' else [a.mode]
    for r in routes:
        for m in modes:
            pr = profile(r, m)
            summarize(pr)
            path = a.csv or os.path.join(WS, 'scratchpad', f'corridor_width_{r}_{m}.csv')
            os.makedirs(os.path.dirname(path), exist_ok=True)
            write_csv(pr, path)
            print(f"  CSV: {path}")


if __name__ == '__main__':
    main()
