#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ローカル経路計画の中身 (ROS 非依存)。単体テストできるようにしてある。

やること: 車体前方の占有格子の上に「行けそうな経路」を何本か引き、
一番良いものを選ぶ。格子は 20Hz で作り直されるので、経路も毎回引き直す
(履歴を持たない = 自己位置誤差が効かない)。

なぜ候補生成 + 評価か:
  A* や RRT のような探索は、この規模 (2.5m 先まで/コリドー幅 0.6m) では
  過剰で、しかも解が毎周期ふらつく。終端の横位置だけを振った 3 次多項式
  なら、曲率が連続で車が追従でき、評価も安定する。

経路の形: x=0 で y=0, y'=0 (いまの車の向きから滑らかに出発)、
  x=L で y=off, y'=end_slope になる 3 次多項式。

    y(u) = a u^3 + b u^2,  u = x/L
    a = end_slope*L - 2*off,  b = 3*off - end_slope*L

  end_slope は「参照 (カメラのコリドー) がその先で向いている方向」。
  ここを 0 に固定すると、経路が必ず車体と平行に終わるので、曲がった
  コリドーに追従できず、コーナーで車の向きがずれたまま進んでしまう
  (実際、0 固定のときはトンネル手前のヘアピンで姿勢を崩して詰まった)。
"""

import math


class Candidate:
    __slots__ = ('offset', 'xs', 'ys', 'curvature', 'clearance',
                 'length', 'reach', 'cost', 'feasible', 'reason')

    def __init__(self, offset, xs, ys, curvature, length):
        self.offset = offset
        self.xs = xs
        self.ys = ys
        self.curvature = curvature
        self.length = length
        # clearance: 経路に沿った「横方向の余裕」の最小値
        # reach    : 経路に沿って「実際に進める距離」(塞がるまで)
        # この 2 つは別物。廊下が狭いこと (clearance が小さい) と、
        # 前が詰まっていること (reach が短い) を混同すると、
        # ただの狭い直線で止まってしまう。
        self.clearance = 0.0
        self.reach = 0.0
        self.cost = float('inf')
        self.feasible = False
        self.reason = ''


def make_candidate(offset, length, end_slope=0.0, n=16):
    """終端で (横位置 offset, 傾き end_slope) になる 3 次多項式経路。"""
    a = end_slope * length - 2.0 * offset
    b = 3.0 * offset - end_slope * length
    xs, ys = [], []
    for k in range(n + 1):
        u = k / float(n)
        xs.append(u * length)
        ys.append(a * u ** 3 + b * u * u)
    # 出発直後の曲率 (u→0): y'' = 2b / L^2
    curvature = 2.0 * b / (length * length)
    return Candidate(offset, xs, ys, curvature, length)


def plan(grid_clearance, offsets, length, params, desired_offset=0.0,
         prev_offset=None, end_slope=0.0):
    """
    候補を生成して評価し、最良の 1 本を返す。

    grid_clearance : f(x, y) -> 障害物までの距離 [m] (LocalGrid.clearance_at)
    offsets        : 終端横位置の候補 [m] (+左)
    length         : 経路長 [m]
    params         : 重みと制約の辞書
    desired_offset : 走りたい横位置 (矢印ゲートの寄せ / 追い越しの避け側)
    prev_offset    : 前回選んだ横位置 (ふらつきを抑えるため)
    end_slope      : 終端で向けたい方向 (参照コリドーの向き, tanθ)

    戻り値: (best, candidates)   best は見つからなければ None
    """
    w_clear = params.get('w_clearance', 1.0)
    w_off = params.get('w_offset', 1.2)
    w_curv = params.get('w_curvature', 0.35)
    w_switch = params.get('w_switch', 0.8)
    safety = params.get('safety_margin_m', 0.14)
    hard_min = params.get('min_clearance_m', 0.13)

    min_reach = params.get('min_reach_m', 0.55)

    cands = []
    for off in offsets:
        c = make_candidate(off, length, end_slope)
        # 経路を先頭から辿り、塞がった所で打ち切る
        clear_min = float('inf')
        reach = 0.0
        prev = (c.xs[0], c.ys[0])
        for x, y in zip(c.xs, c.ys):
            cl = grid_clearance(x, y)
            if cl < hard_min:
                break
            clear_min = min(clear_min, cl)
            reach += math.hypot(x - prev[0], y - prev[1])
            prev = (x, y)
        c.clearance = 0.0 if clear_min == float('inf') else clear_min
        c.reach = reach
        if reach < min(min_reach, length):
            c.reason = 'collision'
            cands.append(c)
            continue
        c.feasible = True
        # クリアランスは「安全域まで」だけ評価する (広い所での差は効かせない)
        clear_term = max(0.0, safety - c.clearance) / max(1e-3, safety)
        # 途中で打ち切られた経路は、その短さぶんだけ不利にする
        reach_term = max(0.0, (length - c.reach) / max(1e-3, length))
        cost = (w_clear * clear_term
                + params.get('w_reach', 1.5) * reach_term
                + w_off * abs(off - desired_offset)
                + w_curv * abs(c.curvature))
        if prev_offset is not None:
            cost += w_switch * abs(off - prev_offset)
        c.cost = cost
        cands.append(c)

    feas = [c for c in cands if c.feasible]
    if not feas:
        return None, cands
    best = min(feas, key=lambda c: c.cost)
    return best, cands


def target_speed(curvature, clearance, free_ahead, params):
    """
    出せる速度を決める。3 つの制約の最小値。

      1. 曲率 (横加速度上限)      v = sqrt(ay / |k|)
      2. 前方の余裕 (止まれる速度) v = sqrt(2 a (free_ahead - margin))
      3. 横の狭さ (通路が細いほど落とす)

    2 と 3 を混同しないこと。狭い直線 (横 0.2m) は遅くはするが止まらない。
    止まるのは「前が詰まっている」ときだけ。
    """
    v_max = params.get('v_max', 2.2)
    v_min = params.get('v_min', 0.55)
    ay = params.get('ay_limit', 3.0)
    decel = params.get('decel', 2.5)
    margin = params.get('stop_margin_m', 0.18)
    tight_ref = params.get('tight_clearance_m', 0.28)
    tight_floor = params.get('tight_speed_floor', 0.45)

    d = free_ahead - margin
    if d <= 0.02:
        # 前が詰まっている。無理に前進させない
        # (BT 側は経路無効として反応制御へ落ちる)。
        return 0.0
    v = v_max
    k = abs(curvature)
    if k > 1e-3:
        v = min(v, math.sqrt(ay / k))
    v = min(v, math.sqrt(2.0 * decel * d))
    if clearance < tight_ref:
        f = max(tight_floor, clearance / tight_ref)
        v *= f
    return max(v_min, min(v_max, v))


def pure_pursuit_steer(xs, ys, lookahead, wheelbase, max_steer):
    """
    経路への追従操舵 (Pure Pursuit)。

    経路上で車から lookahead だけ離れた点を狙う。
    δ = atan(2 L sin(α) / ld)   (α は目標点の方位)
    """
    tx, ty = None, None
    for x, y in zip(xs, ys):
        if math.hypot(x, y) >= lookahead:
            tx, ty = x, y
            break
    if tx is None:
        if not xs:
            return 0.0, None
        tx, ty = xs[-1], ys[-1]
    ld = max(0.05, math.hypot(tx, ty))
    alpha = math.atan2(ty, tx)
    steer = math.atan2(2.0 * wheelbase * math.sin(alpha), ld)
    return max(-max_steer, min(max_steer, steer)), (tx, ty)


# =====================================================================
# 円弧候補 (ヘアピン対応)
# =====================================================================
def make_arc(curvature, length, n=16):
    """
    曲率一定の円弧を車体座標で作る。

    多項式候補は「終端で車体と平行」しか作れないので、90度以上曲がる
    ヘアピン (①トンネルの八角コーナー) を表現できない。車の最小回転半径は
    L/tan(δmax) = 0.210/tan(0.42) ≒ 0.47m なので、曲率 ±2.12 [1/m] まで
    振れば実際に曲がれる範囲を網羅できる。
    """
    xs, ys = [], []
    for k in range(n + 1):
        s = length * k / float(n)
        if abs(curvature) < 1e-6:
            x, y = s, 0.0
        else:
            r = 1.0 / curvature
            th = s * curvature
            x = r * math.sin(th)
            y = r * (1.0 - math.cos(th))
        xs.append(x)
        ys.append(y)
    c = Candidate(ys[-1], xs, ys, curvature, length)
    return c


def plan_arcs(grid_clearance, curvatures, length, params,
              reference=None, prev_curvature=None, desired_offset=0.0):
    """
    円弧候補を評価して最良の 1 本を返す。

    reference : [(x, y), ...] 走路 (占有格子から抽出した中心線)。
                与えられたら「参照からのずれ」を主コストにする。
                無ければ desired_offset (終端の横位置) を使う。
    """
    w_clear = params.get('w_clearance', 1.0)
    w_ref = params.get('w_reference', 2.0)
    w_off = params.get('w_offset', 1.2)
    w_curv = params.get('w_curvature', 0.15)
    w_switch = params.get('w_switch', 0.4)
    w_reach = params.get('w_reach', 1.5)
    safety = params.get('safety_margin_m', 0.14)
    hard_min = params.get('min_clearance_m', 0.13)
    min_reach = params.get('min_reach_m', 0.35)

    cands = []
    for k in curvatures:
        c = make_arc(k, length)
        clear_min = float('inf')
        reach = 0.0
        prev = (c.xs[0], c.ys[0])
        for x, y in zip(c.xs, c.ys):
            cl = grid_clearance(x, y)
            if cl < hard_min:
                break
            clear_min = min(clear_min, cl)
            reach += math.hypot(x - prev[0], y - prev[1])
            prev = (x, y)
        c.clearance = 0.0 if clear_min == float('inf') else clear_min
        c.reach = reach
        if reach < min(min_reach, length):
            c.reason = 'collision'
            cands.append(c)
            continue
        c.feasible = True

        clear_term = max(0.0, safety - c.clearance) / max(1e-3, safety)
        reach_term = max(0.0, (length - c.reach) / max(1e-3, length))
        cost = w_clear * clear_term + w_reach * reach_term + w_curv * abs(k)
        if reference:
            # 参照走路との距離。ヘアピンでは参照の x が単調でなくなるので、
            # 「同じ x での差」ではなく「最近傍点までの距離」で測る。
            err = 0.0
            for rx, ry in reference:
                err += min(math.hypot(x - rx, y - ry)
                           for x, y in zip(c.xs, c.ys))
            cost += w_ref * (err / len(reference))
        else:
            cost += w_off * abs(c.offset - desired_offset)
        if prev_curvature is not None:
            cost += w_switch * abs(k - prev_curvature)
        c.cost = cost
        cands.append(c)

    feas = [c for c in cands if c.feasible]
    if not feas:
        return None, cands
    return min(feas, key=lambda c: c.cost), cands


def _interp_ref(reference, x):
    """参照走路 [(x,y)...] を x で線形補間する。範囲外は端の値。"""
    if not reference:
        return None
    if x <= reference[0][0]:
        return reference[0][1]
    for (x0, y0), (x1, y1) in zip(reference, reference[1:]):
        if x0 <= x <= x1:
            t = (x - x0) / max(1e-6, (x1 - x0))
            return y0 + t * (y1 - y0)
    return reference[-1][1]
