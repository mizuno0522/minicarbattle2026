#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
大域走路 (ルート) の生成。config/route.yaml を作る。

コースの中心線をそのまま走るのではなく、ギミックごとの事情を織り込んだ
「走りたいライン」を作る。コース形状 (minicar_sim/course.py) は物理の真値で
触らない。ここで作るのは意図の側。

織り込んでいる事情 (レギュレーション p.24 の実測領域):
  ④低μ/高μ路  内側が滑り板 (低μ)、外側が人工芝 (高μ)。境界を跨ぐと
               左右輪の摩擦が違ってスピンするので、**外側 (芝) に寄せて**
               片側の路面だけで走る。
  ⑦でこぼこ道  内側だけに設置されている。外側に寄せて避ける。
  ②坂道       斜めに乗ると片輪から乗り上げて姿勢を崩す。
               **直角に入り、直角に出る**。そのぶん手前で早めに向きを変える
               (大回り) ほうが安定する。

  python3 make_route.py            # route.yaml を作り直す
  python3 make_route.py --plot /tmp/route.png   # 確認用の画像も出す
"""

import argparse
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
SIM_SCRIPTS = os.path.normpath(
    os.path.join(HERE, '..', '..', 'minicar_sim', 'scripts'))

sys.path.insert(0, SIM_SCRIPTS)
from course import default_course, WALLS_M, GIMMICK_AREAS, NARROW_DIVIDER_INDEX

OUT = os.path.join(HERE, '..', 'config', 'route.yaml')

# --- 図面から実測したギミック領域 (x0, y0, x1, y1) ---
# ④人工芝の全体は x 8.44〜10.23 / y 3.24〜6.33 だが、寄せる対象は
# 「④を north 方向に通過する区間」だけに限る。全体を対象にすると、
# 同じ箱に入る L3 レーン (y≈3.98 を west へ走る区間) まで引っ張られて
# ルートが遠回りする (実際にそうなった)。
# y1 は滑り板の北端 5.52 の手前まで。6.15 まで伸ばしていたら、外周の
# 八角コーナー (斜め板 (10.293,5.196)-(9.787,6.000)) に x=9.82 のまま突っ込み、
# 壁まで 0.169m しか残らなかった (2026-09-13 通路幅プロファイルで実測)。
# ★2026-09-19: 座標は course.py の較正後の値 (記載寸法ベース) から取る。以前はここに
#   図形の読み取り値を直書きしていた。上のコメントの数値は較正前のもの。
_AREA = {n: (x0, y0, x1, y1) for n, x0, y0, x1, y1 in GIMMICK_AREAS}
_PLATE = _AREA['MU_LOW']              # ④滑り板 (8.45, 4.20, 9.45, 5.20)
TURF = (8.90, _PLATE[1] + 0.22, 10.23, _PLATE[3] - 0.12)
ROUGH = _AREA['ROUGH']                # ⑦でこぼこ道 (内側のみ)
SLOPE = _AREA['SLOPE']                # ②坂道
# ④滑り板の南側を東西に横切る区間 (L3 レーン)。ここも避ける必要がある。
MU_CROSS = (_PLATE[0] - 0.20, _PLATE[1] - 0.13, _PLATE[2] + 0.20, _PLATE[1] + 0.27)
# 滑り板の南端から 0.30 m 南。0.19 (車体半幅+0.08) では、車が参照線の北へ 0.1 m ふくらんだ時に左輪が
# 滑り板の南端にかかった (sim 2026-09-19: 滑り板またぎ 1.0 % → 0 %)。
MU_CROSS_Y = _PLATE[1] - 0.30

# --- 寄せの目標 (車体半幅 0.11m + 余裕を見た中心線の位置) ---
# 寄せ先は「左右のマージンが等しくなる位置」に置く。片側だけ余裕があっても、
# 追従誤差 (最大 0.35m) が出た瞬間に狭い側へ乗り上げるため。
#   ④: 滑り板の外縁 9.36 と 外壁 10.28 の間 → 車体半幅0.11を引いて中央
MU_TARGET_X = round((_PLATE[2] + 10.28) / 2, 3)   # 滑り板の外縁と外壁 10.28 の中央
#   ⑦: 外壁 0.00 と でこぼこ 0.92 の間
ROUGH_TARGET_X = 0.46     # でこぼこから 0.35m / 外壁から 0.35m
SLOPE_CROSS_X = round((SLOPE[0] + SLOPE[2]) / 2, 3)   # 坂道を直角に横断する x (坂道の中央)
SLOPE_APPROACH = 0.55     # 坂道の上下でこれだけ直進してから曲がる (直角進入)。x 方向の判定幅にも使う
# ✎ 2026-09-28: y 方向 (進入側・退出側) の直進は車の寸法から決める。参照線は後軸中心 (base_link) なので、
#   前輪が坂の手前の縁に掛かる時 (後軸は縁の WHEELBASE 手前) から後軸が奥の縁を抜けるまで真っ直ぐなら、
#   片輪から乗り上げない。進入側 = ホイールベース 0.21 + 余裕 0.05、退出側 = 余裕 0.05。
#   0.55 のままだと、坂道を 5.95〜7.05 に直した新しいコースでは直進が y 2.45〜4.15 となって L2・L3 の
#   車線中心 (2.6・4.0) を越え、曲がる余地が無くなる (参照線の曲率 4.4 = 半径 0.23 m、車の限界 0.47 m。
#   Pure Pursuit は曲がり切れず坂道を外した)。ショートカットは南 (L2) → 北 (L3) に渡る
SLOPE_WHEELBASE_M = 0.21
SLOPE_APPROACH_IN = SLOPE_WHEELBASE_M + 0.05     # 進入側 (南)
SLOPE_APPROACH_OUT = 0.05                        # 退出側 (北)
# 坂道の前後の曲がり角は、円弧で明示的に作る (寄せ＋平滑化だけだと角が尖って曲率 3.6〜4.4 になり、
# Pure Pursuit が曲がり切れない)。車の最小回転半径は 0.47 m (曲率 2.13)。
#   進入: L2 を西へ走り、y = SLOPE_ENTRY_Y で右へ 90 度曲がって北へ。直進は後軸 y 2.74 から始めるので、
#         半径 = 2.74 - SLOPE_ENTRY_Y。L1/L2 の仕切り (y 1.90) から参照線の壁余裕 0.30 m の y 2.20 まで寄せて
#         半径 0.54 m。
#   退出: 後軸が y 3.65 を抜けたら右へ 90 度曲がって東へ。L3 の北壁 (y 4.70) の余裕 0.30 m までは 0.75 m
#         あるが、余裕を残して 0.55 m。そのあと L3 の参照線へ戻す。
#   寄せと戻しは余弦の遷移 (最大曲率 = 寄せ幅 π² / (2 L²))
SLOPE_ENTRY_Y = 1.90 + 0.30
SLOPE_R_IN = SLOPE[1] - SLOPE_APPROACH_IN - SLOPE_ENTRY_Y       # 0.54
SLOPE_R_OUT = 0.55
SLOPE_BLEND_IN_M = 1.2
SLOPE_BLEND_OUT_M = 1.0


def in_box(x, y, box, margin=0.0):
    return (box[0] - margin <= x <= box[2] + margin
            and box[1] - margin <= y <= box[3] + margin)


def _runs(flags):
    """True が続く区間を (開始, 終了) の添字で返す (閉ループとして扱わない)。"""
    runs, i, n = [], 0, len(flags)
    while i < n:
        if flags[i]:
            j = i
            while j + 1 < n and flags[j + 1]:
                j += 1
            runs.append((i, j))
            i = j + 1
        else:
            i += 1
    return runs


def shift_region(pts, box, target_x, taper_m=1.6):
    """
    領域を通っている区間だけ、x を target_x へ寄せる。

    重要: 判定は「領域の中に居るか (x も y も)」で行い、寄せの戻しは
    **経路に沿った距離** で行う。y だけで判定すると、蛇行コースでは
    同じ y を通る別レーン (反対側の車線) まで一緒に引っ張られて、
    ルートが壁を突き抜ける (実際にそうなった)。
    """
    p = list(pts)
    # 領域の 0.15m 手前から「中」とみなし、寄せ戻しの taper を長め (1.6m) に
    # 取ることで、領域に入る前に寄せ終わる。margin を大きくしすぎると
    # 関係ない区間まで巻き込んで壁に寄る (実測: 壁まで 0.018m まで詰めた)。
    inside = [in_box(x, y, box, margin=0.15) for x, y in p]
    if not any(inside):
        return p
    seg = [0.0] + [math.hypot(p[i][0] - p[i-1][0], p[i][1] - p[i-1][1])
                   for i in range(1, len(p))]
    out = list(p)
    for i0, i1 in _runs(inside):
        # 前後に taper_m ぶんの区間を足して、そこで滑らかに戻す
        j0 = i0
        d = 0.0
        while j0 > 0 and d < taper_m:
            d += seg[j0]
            j0 -= 1
        j1 = i1
        d = 0.0
        while j1 < len(p) - 1 and d < taper_m:
            j1 += 1
            d += seg[j1]
        for k in range(j0, j1 + 1):
            if i0 <= k <= i1:
                w = 1.0
            elif k < i0:
                # i0 までの距離で線形に立ち上げる
                dd = sum(seg[k+1:i0+1])
                w = max(0.0, 1.0 - dd / taper_m)
            else:
                dd = sum(seg[i1+1:k+1])
                w = max(0.0, 1.0 - dd / taper_m)
            x, y = out[k]
            out[k] = (x + w * (target_x - x), y)
    return out


def perpendicular_slope(pts, box, cross_x, approach, taper_m=1.2,
                        approach_in=None, approach_out=None):
    """
    坂道を直角に横断する形に差し替える。

    坂を斜めに乗ると片輪から乗り上げて姿勢を崩すので、坂の上では
    真っ直ぐ (x 一定) にする。手前と出口は taper で戻すため、結果として
    早めに向きを変える「大回り」になる。

    ここも判定は坂道の箱の中に居る区間だけに限る (y だけで判定すると
    別レーンを巻き込む)。
    """
    p = list(pts)
    y0 = box[1] - (approach if approach_in is None else approach_in)
    y1 = box[3] + (approach if approach_out is None else approach_out)
    inside = [(box[0] - approach <= x <= box[2] + approach) and (y0 <= y <= y1)
              and (box[0] - 0.6 <= x <= box[2] + 0.6)
              for x, y in p]
    if not any(inside):
        return p
    seg = [0.0] + [math.hypot(p[i][0] - p[i-1][0], p[i][1] - p[i-1][1])
                   for i in range(1, len(p))]
    out = list(p)
    for i0, i1 in _runs(inside):
        j0, d = i0, 0.0
        while j0 > 0 and d < taper_m:
            d += seg[j0]; j0 -= 1
        j1, d = i1, 0.0
        while j1 < len(p) - 1 and d < taper_m:
            j1 += 1; d += seg[j1]
        for k in range(j0, j1 + 1):
            if i0 <= k <= i1:
                w = 1.0
            elif k < i0:
                w = max(0.0, 1.0 - sum(seg[k+1:i0+1]) / taper_m)
            else:
                w = max(0.0, 1.0 - sum(seg[i1+1:k+1]) / taper_m)
            x, y = out[k]
            out[k] = (x + w * (cross_x - x), y)
    return out


def _blend(p0, p1, step=0.03, along='x'):
    """p0 → p1 を、along 方向に等速・横方向は余弦で移る点列 (両端で向きが along に平行)。"""
    n = max(2, int(math.ceil(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / step)))
    out = []
    for k in range(n + 1):
        t = k / n
        w = 0.5 - 0.5 * math.cos(math.pi * t)
        if along == 'x':
            out.append((p0[0] + t * (p1[0] - p0[0]), p0[1] + w * (p1[1] - p0[1])))
        else:
            out.append((p0[0] + w * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])))
    return out


def _arc(c, r, a0, a1, step=0.03):
    n = max(2, int(math.ceil(abs(a1 - a0) * r / step)))
    return [(c[0] + r * math.cos(a0 + (a1 - a0) * k / n),
             c[1] + r * math.sin(a0 + (a1 - a0) * k / n)) for k in range(n + 1)]


def slope_fillet(pts):
    """
    坂道の区間 (L2 西向き → 坂道を北へ直進 → L3 東向き) を、直線と円弧で作り直す。
    寸法は SLOPE_* の説明を参照。前後は元の参照線へ余弦で戻す。
    """
    p = list(pts)
    cx = SLOPE_CROSS_X
    ya = SLOPE_ENTRY_Y
    y_in = SLOPE[1] - SLOPE_APPROACH_IN          # 坂道の直進の始まり (後軸)
    y_out = SLOPE[3] + SLOPE_APPROACH_OUT        # 直進の終わり
    xe = cx + SLOPE_R_IN                         # 進入の円弧の始まり
    xo = cx + SLOPE_R_OUT                        # 退出の円弧の終わり
    yo = y_out + SLOPE_R_OUT
    # 置き換える区間: L2 の車線で (xe + 寄せ長, 2.6) に一番近い点 〜 L3 の車線で (xo + 戻し長, 4.0) に一番近い点
    def nearest(tx, ty, ylo, yhi, start=0):
        c = [i for i in range(start, len(p)) if ylo < p[i][1] < yhi]
        return min(c, key=lambda i: math.hypot(p[i][0] - tx, p[i][1] - ty))
    i0 = nearest(xe + SLOPE_BLEND_IN_M, 2.6, 1.95, 3.25)           # L2 の車線
    i1 = nearest(xo + SLOPE_BLEND_OUT_M, 4.0, 3.35, 4.65, i0)      # L3 の車線
    seg = _blend(p[i0], (xe, ya), along='x')
    seg += _arc((xe, y_in), SLOPE_R_IN, -math.pi / 2, -math.pi)[1:]
    seg += [(cx, y_in + k * 0.03) for k in range(1, int((y_out - y_in) / 0.03))] + [(cx, y_out)]
    seg += _arc((xo, y_out), SLOPE_R_OUT, math.pi, math.pi / 2)[1:]
    seg += _blend((xo, yo), p[i1], along='x')[1:-1]
    return p[:i0] + seg + p[i1:]


def shift_region_y(pts, box, target_y, taper_m=0.9):
    """shift_region の y 版 (東西に走る区間を南北へ寄せる)。"""
    p = list(pts)
    inside = [in_box(x, y, box, margin=0.05) for x, y in p]
    if not any(inside):
        return p
    seg = [0.0] + [math.hypot(p[i][0] - p[i-1][0], p[i][1] - p[i-1][1])
                   for i in range(1, len(p))]
    out = list(p)
    for i0, i1 in _runs(inside):
        j0, d = i0, 0.0
        while j0 > 0 and d < taper_m:
            d += seg[j0]; j0 -= 1
        j1, d = i1, 0.0
        while j1 < len(p) - 1 and d < taper_m:
            j1 += 1; d += seg[j1]
        for k in range(j0, j1 + 1):
            if i0 <= k <= i1:
                w = 1.0
            elif k < i0:
                w = max(0.0, 1.0 - sum(seg[k+1:i0+1]) / taper_m)
            else:
                w = max(0.0, 1.0 - sum(seg[i1+1:k+1]) / taper_m)
            x, y = out[k]
            out[k] = (x, y + w * (target_y - y))
    return out


def resample(pts, step=0.06):
    """等間隔に打ち直す (経路長ベースの参照に使うため)。"""
    p = np.asarray(pts, float)
    seg = np.hypot(*(p[1:] - p[:-1]).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = cum[-1]
    n = max(8, int(total / step))
    s = np.linspace(0.0, total, n, endpoint=False)
    x = np.interp(s, cum, p[:, 0])
    y = np.interp(s, cum, p[:, 1])
    return [(float(a), float(b)) for a, b in zip(x, y)]


def smooth(pts, iters=60, w=0.25):
    """折れを丸める (両隣との平均へ少しずつ寄せる。閉ループとして扱う)。"""
    p = np.asarray(pts, float)
    for _ in range(iters):
        prev = np.roll(p, 1, axis=0)
        nxt = np.roll(p, -1, axis=0)
        p = (1 - w) * p + w * 0.5 * (prev + nxt)
    return [(float(a), float(b)) for a, b in p]


# --- 壁からの最小余裕 (参照線として許す下限) ---
# コリドー半幅 0.300 = 車体半幅 0.095 + 壁下限 0.123 + 追従誤差の取り分。
# 参照線がこれより壁に寄っていると、追従誤差を使う前に壁下限に当たる。
# 寄せ (shift_region) の taper が東西区間の x を引っ張って角を壁側に
# 押し出すことがあるので、最後に「壁から押し戻す」パスで保証する。
MIN_ROUTE_CLEAR = 0.30


def push_off_walls(pts, min_clear=MIN_ROUTE_CLEAR, iters=30, step=0.03):
    """壁まで min_clear 未満の点を、最寄りの壁の法線方向へ押し戻す。

    1 回の移動量を step に抑えて反復し、押した後に軽く平滑化する。
    通路が min_clear*2 より狭い所 (⑤狭い道の仕切りあり 0.78m) では両側から
    押されて中央に落ち着く。戻り値は (点列, 押した点の数, 押す前の最小余裕)。
    """
    w = np.asarray(WALLS_M, float)
    a = w[:, :2]
    ab = w[:, 2:] - a
    L2 = np.maximum(1e-9, (ab * ab).sum(axis=1))
    p = np.asarray(pts, float)
    before = None
    moved = set()
    for _ in range(iters):
        any_move = False
        for i in range(len(p)):
            t = np.clip(((p[i] - a) * ab).sum(axis=1) / L2, 0, 1)
            proj = a + t[:, None] * ab
            dv = p[i] - proj
            d = np.hypot(dv[:, 0], dv[:, 1])
            k = int(np.argmin(d))
            if before is None or d[k] < before:
                before = d[k] if before is None else min(before, d[k])
            if d[k] < min_clear - 1e-4:
                n = dv[k] / max(1e-9, d[k])
                p[i] = p[i] + n * min(step, min_clear - d[k])
                moved.add(i)
                any_move = True
        if not any_move:
            break
        # 押した所の折れだけ丸める (両隣との平均へ少し寄せる)
        if moved:
            q = p.copy()
            for i in moved:
                q[i] = 0.5 * p[i] + 0.25 * (p[i - 1] + p[(i + 1) % len(p)])
            p = q
    return [(float(x), float(y)) for x, y in p], len(moved), (before or 0.0)


def min_wall_clearance(pts):
    """ルート上の点から壁までの最小距離 (安全確認用)。"""
    w = np.asarray(WALLS_M, float)
    a = w[:, :2]
    b = w[:, 2:]
    ab = b - a
    L2 = np.maximum(1e-9, (ab * ab).sum(axis=1))
    worst = 1e9
    for x, y in pts:
        t = np.clip(((np.array([x, y]) - a) * ab).sum(axis=1) / L2, 0, 1)
        proj = a + t[:, None] * ab
        d = np.hypot(proj[:, 0] - x, proj[:, 1] - y).min()
        worst = min(worst, d)
    return worst


def build(use_shortcut):
    course = default_course(use_shortcut=use_shortcut)
    pts = [(float(x), float(y)) for x, y in course.center]

    # ④ 低μ/高μ: 外側 (人工芝) に寄せて、境界を跨がない
    pts = shift_region(pts, TURF, MU_TARGET_X)
    # ④ 滑り板の南側を東西に横切る区間 (L3 レーン, y≈3.98)。
    #    北向き通過区間だけ寄せていたら、この横断部で滑り板の南端を
    #    踏んでいた (実測 x 8.42〜9.06, y≈4.05 で 6.4% 乗り上げ)。
    #    滑り板 y0=3.93 の手前を通るよう、少し南へずらす。
    pts = shift_region_y(pts, MU_CROSS, MU_CROSS_Y)
    # ⑦ でこぼこ道: 内側だけなので外側へ避ける
    pts = shift_region(pts, ROUGH, ROUGH_TARGET_X)
    # ② 坂道: 直角に入って直角に出る (ショートカット経路のときだけ通る)
    if use_shortcut:
        pts = perpendicular_slope(pts, SLOPE, SLOPE_CROSS_X, SLOPE_APPROACH,
                                  approach_in=SLOPE_APPROACH_IN, approach_out=SLOPE_APPROACH_OUT)

    pts = smooth(resample(pts, 0.06), iters=10, w=0.2)
    if use_shortcut:
        pts = slope_fillet(pts)
    # 参照線の壁余裕を保証する (上の寄せで角が壁側へ出た所を押し戻す)
    pts, n_pushed, clr_before = push_off_walls(pts)
    if n_pushed:
        print(f'  push_off_walls: {n_pushed} 点を押し戻した '
              f'(押す前の最小余裕 {clr_before:.3f}m → 下限 {MIN_ROUTE_CLEAR}m)')
    pts = resample(pts, 0.06)
    return pts, course


# --- ⑥矢印信号の分岐 (✎ 2026-09-28) ---
# 決勝は矢印の指示側の狭い道 (⑤、中央に仕切り) を通ると +0.5 周/回。参照線 (shortcut) は仕切りの北側
# (西へ走るときの右) を通るので、南側 (左) を通る分岐 'shortcut_arrow_left' を足す。どちらに乗るかは
# route_guide が看板に近づく間の検出で決める。
_DIV = WALLS_M[NARROW_DIVIDER_INDEX]                     # (4.964, 5.40, 3.104, 5.40)
ARROW_LEFT_Y = round((4.70 + _DIV[1]) / 2, 3)            # 南側の車線の中央 (L3/L4 の壁 4.70 と仕切りの間) 5.05
# 仕切りの端の外まで車線の中央に保つ長さ。入口 (東) は 0.15 → 0.6 m (✎ 2026-09-28): MPPI は 2.5 m/s で寄せに
# 入り、参照線から北へ 0.3 m ほど遅れる。0.15 m では遅れを取り戻す前に仕切りの東の先端に来て、13 周中 3 回
# 車体をかすめた。出口 (西) は左上の角と重ならないよう 0.15 m のまま
ARROW_HOLD_IN_M = 0.6
ARROW_HOLD_OUT_M = 0.15
ARROW_BLEND_IN_M = 2.0                                   # 寄せ (曲率 0.43)。1.35 (曲率 1.0) では 2.5 m/s の MPPI が
                                                         # 寄り切れず、仕切りの先端の手前で詰まった (sim 6 回中 5 回)
ARROW_BLEND_OUT_M = 1.6                                 # 1.2 だと左上の角の曲がり始めと重なって曲率 2.19 (限界 2.13)。1.6 で 1.46


def arrow_branch(pts):
    """本線の点列から、狭い道を仕切りの南側で通る分岐を作る (上の車線を西へ走る区間だけ y を寄せる)。"""
    x_w, x_e = min(_DIV[0], _DIV[2]) - ARROW_HOLD_OUT_M, max(_DIV[0], _DIV[2]) + ARROW_HOLD_IN_M
    out = []
    for x, y in pts:
        if not (4.75 < y < 6.10):
            out.append((x, y))
            continue
        if x_w <= x <= x_e:
            w = 1.0
        elif x_e < x < x_e + ARROW_BLEND_IN_M:
            w = 0.5 + 0.5 * math.cos(math.pi * (x - x_e) / ARROW_BLEND_IN_M)
        elif x_w - ARROW_BLEND_OUT_M < x < x_w:
            w = 0.5 + 0.5 * math.cos(math.pi * (x_w - x) / ARROW_BLEND_OUT_M)
        else:
            w = 0.0
        out.append((x, y + w * (ARROW_LEFT_Y - y)))
    return out


def add_arrow_branch(path):
    """仕上がった route.yaml (実走行の取り込み・局所の余裕の後) に分岐を書き足す。"""
    with open(path) as f:
        head = [l for l in f if l.startswith('#')]
    data = yaml.safe_load(open(path))
    pts = [tuple(p) for p in data['shortcut']['waypoints']]
    br = resample(arrow_branch(pts), 0.06)
    seg = np.hypot(*(np.diff(np.asarray(br), axis=0)).T)
    data['shortcut_arrow_left'] = dict(waypoints=[[round(x, 3), round(y, 3)] for x, y in br],
                                       total_length_m=round(float(seg.sum()), 3),
                                       width_m=data['shortcut']['width_m'])
    with open(path, 'w') as f:
        f.writelines(head)
        yaml.safe_dump(data, f, sort_keys=False, default_flow_style=None)
    print(f"shortcut_arrow_left: {len(br)}点 全長 {seg.sum():.2f}m 壁までの最小距離 {min_wall_clearance(br):.3f}m")


# --- ④滑り板の上を回る外周 (✎ 2026-10-11 実機) ---
# 'outer' は滑り板を避けて板と東の壁の間 (幅 0.85 m) を鋭く 2 回曲がる。実機の 2.4 m/s の周でここが膨らみ
# (北の壁まで約 0.1 m)、壁の前で止まって後退も出た。ユーザー目視では板に乗っても滑らずに抜けていたので、
# L3/L4 仕切りの先端を半径 1.0 m の半円で回る 'outer_plate' を足す (実機の最小半径は約 1.0 m)。
PLATE_ARC_C = (8.35, 4.75)          # 半円の中心。仕切りの先端 (8.10, 4.70) から 0.25 m 東
PLATE_ARC_R = 1.0
PLATE_BLEND_X = 6.80                # ここから東で 'outer' を離れ、ここで戻る


def add_plate_route(path):
    with open(path) as f:
        head = ''.join(ln for ln in f if ln.startswith('#'))
    with open(path) as f:
        data = yaml.safe_load(f)
    pts = [(float(x), float(y)) for x, y in data['outer']['waypoints']]
    cx, cy = PLATE_ARC_C
    i0 = next(i for i, (x, y) in enumerate(pts) if 3.6 < y < 4.4 and x > PLATE_BLEND_X and pts[i - 1][0] < x)
    i1 = next(i for i, (x, y) in enumerate(pts) if i > i0 and y > 5.3 and x < PLATE_BLEND_X)
    y_in, y_out = cy - PLATE_ARC_R, cy + PLATE_ARC_R
    mid = (_blend(pts[i0], (cx, y_in)) + _arc((cx, cy), PLATE_ARC_R, -math.pi / 2, math.pi / 2)
           + _blend((cx, y_out), pts[i1]))
    out = resample(smooth(resample(pts[:i0] + mid + pts[i1 + 1:], 0.06), iters=10, w=0.2), 0.06)
    seg = np.hypot(*(np.diff(np.asarray(out), axis=0)).T)
    data['outer_plate'] = dict(waypoints=[[round(x, 3), round(y, 3)] for x, y in out],
                               total_length_m=round(float(seg.sum()), 3),
                               width_m=data['outer']['width_m'])
    with open(path, 'w') as f:
        f.write(head)
        yaml.safe_dump(data, f, sort_keys=False, default_flow_style=None)
    print(f"outer_plate: {len(out)}点 全長 {seg.sum():.2f}m (outer {data['outer']['total_length_m']:.2f}m) "
          f"壁までの最小距離 {min_wall_clearance(out):.3f}m")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--add-plate-route', default='',
                    help="仕上がった route.yaml に ④滑り板の上を回る外周 (outer_plate) を書き足して終わる")
    ap.add_argument('--out', default=OUT)
    ap.add_argument('--plot', default='')
    ap.add_argument('--add-arrow-branch', default='',
                    help='仕上がった route.yaml に ⑥矢印の左の分岐 (shortcut_arrow_left) を書き足して終わる')
    a = ap.parse_args()
    if a.add_arrow_branch:
        add_arrow_branch(a.add_arrow_branch)
        return
    if a.add_plate_route:
        add_plate_route(a.add_plate_route)
        return

    data = {}
    for name, sc in (('shortcut', True), ('outer', False)):
        pts, course = build(sc)
        seg = np.hypot(*(np.diff(np.asarray(pts), axis=0)).T)
        clr = min_wall_clearance(pts)
        data[name] = dict(
            waypoints=[[round(x, 3), round(y, 3)] for x, y in pts],
            total_length_m=round(float(seg.sum()), 3),
            width_m=float(course.half * 2))
        print(f'{name:9s}: {len(pts)}点 全長 {seg.sum():.2f}m '
              f'壁までの最小距離 {clr:.3f}m '
              f'{"★車体半幅0.11mを割っている" if clr < 0.13 else ("★参照線の下限0.30mを割っている" if clr < MIN_ROUTE_CLEAR - 0.01 else "OK")}')

    with open(a.out, 'w') as f:
        f.write('# 大域走路 (ルート)。make_route.py が生成する。手で編集しない。\n'
                '# コースの中心線に、ギミックごとの走り方を織り込んである:\n'
                '#   ④低μ/高μ … 外側(人工芝)に寄せて境界を跨がない\n'
                '#   ⑦でこぼこ … 内側だけなので外側へ避ける\n'
                '#   ②坂道     … 直角に入って直角に出る (手前で早めに向きを変える)\n')
        yaml.safe_dump(data, f, sort_keys=False, default_flow_style=None)
    print('wrote', os.path.abspath(a.out))

    if a.plot:
        import cv2
        S = 110
        W, H = int(11.0 * S), int(7.0 * S)
        img = np.full((H, W, 3), 245, np.uint8)
        def px(x, y): return int(x * S), int(H - y * S)
        for name, box, col in (('turf', TURF, (140, 220, 140)),
                               ('rough', ROUGH, (230, 220, 140)),
                               ('slope', SLOPE, (150, 200, 240))):
            cv2.rectangle(img, px(box[0], box[1]), px(box[2], box[3]), col, -1)
        sys.path.insert(0, SIM_SCRIPTS)
        from course import WALL_COLORS
        for i, (x0, y0, x1, y1) in enumerate(WALLS_M):
            c = (40, 40, 200) if WALL_COLORS[i] == 'red' else (90, 90, 90)
            cv2.line(img, px(x0, y0), px(x1, y1), c, 3)
        base = default_course(True).center
        for p, q in zip(base[:-1], base[1:]):
            cv2.line(img, px(*p), px(*q), (180, 180, 180), 1)
        pts, _ = build(True)
        for p, q in zip(pts[:-1], pts[1:]):
            cv2.line(img, px(*p), px(*q), (0, 140, 0), 2)
        cv2.imwrite(a.plot, img)
        print('plot', a.plot)


if __name__ == '__main__':
    main()
