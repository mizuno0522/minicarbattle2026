#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ローカル経路計画の単体テスト (ROS 不要)。

    python3 test_planner.py

検証する性質:
  - 真っ直ぐ空いていれば真っ直ぐ行く
  - 前方に障害物があれば空いている側へ逃げる (逃げ側の符号まで見る)
  - 塞がれていれば「経路なし」を返す (BT が反応制御へ落ちる)
  - 狭い道では大きく振らない
  - 矢印ゲートの寄せ (desired_offset) が経路に反映される
  - 速度が曲率と余裕で落ちる
  - Pure Pursuit の操舵符号
  - path_follow_controller に複製した Pure Pursuit が本体と一致する
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
for _pkg in ('minicar_fusion', 'minicar_control'):
    sys.path.insert(0, os.path.normpath(
        os.path.join(HERE, '..', '..', _pkg, 'scripts')))

from path_search import (plan, make_candidate, target_speed,
                         pure_pursuit_steer, plan_arcs, make_arc)
from local_grid import LocalGrid

FAILS = []

PARAMS = dict(w_clearance=1.0, w_offset=1.2, w_curvature=0.08, w_switch=0.8,
              w_reach=1.5, w_reference=3.0, safety_margin_m=0.14,
              min_clearance_m=0.085, min_reach_m=0.55)
SPEED = dict(v_max=2.2, v_min=0.55, ay_limit=3.0, decel=2.5, stop_margin_m=0.18,
             tight_clearance_m=0.28, tight_speed_floor=0.45)
OFFSETS = [-0.4, -0.32, -0.24, -0.16, -0.08, 0.0, 0.08, 0.16, 0.24, 0.32, 0.4]


def check(cond, label, detail=''):
    if cond:
        print(f'[OK  ] {label}')
    else:
        print(f'[FAIL] {label}  {detail}')
        FAILS.append(label)


def corridor_grid(half_width=0.45, obstacles=()):
    """まっすぐな廊下 + 任意の障害物の格子を作る。"""
    g = LocalGrid()
    g.clear()
    n = int(2.4 / g.res)
    for k in range(n):
        x = k * g.res
        g.add_point(x, +half_width, 0.02)
        g.add_point(x, -half_width, 0.02)
    for (ox, oy, r) in obstacles:
        g.add_point(ox, oy, r)
    g.finish()
    return g


# =====================================================================
def test_straight():
    g = corridor_grid()
    best, cands = plan(g.clearance_at, OFFSETS, 1.6, PARAMS)
    check(best is not None, '空いた廊下で経路が見つかる')
    check(abs(best.offset) < 1e-6, '真っ直ぐ空いていれば横に振らない',
          f'offset={best.offset:+.2f}')
    check(best.clearance > 0.35, 'クリアランスが廊下半幅ぶんある',
          f'{best.clearance:.2f}m')
    check(abs(best.reach - 1.6) < 0.05, '経路の端まで進める', f'{best.reach:.2f}m')


def test_avoid_obstacle_left():
    """右寄りに他車 → 左へ逃げる。"""
    g = corridor_grid(obstacles=[(1.0, -0.18, 0.14)])
    best, _ = plan(g.clearance_at, OFFSETS, 1.6, PARAMS)
    check(best is not None and best.offset > 0.05,
          '右の障害物を左へ避ける', f'offset={best.offset:+.2f}')


def test_avoid_obstacle_right():
    g = corridor_grid(obstacles=[(1.0, +0.18, 0.14)])
    best, _ = plan(g.clearance_at, OFFSETS, 1.6, PARAMS)
    check(best is not None and best.offset < -0.05,
          '左の障害物を右へ避ける', f'offset={best.offset:+.2f}')


def test_blocked():
    """
    行き止まりの扱い。

    設計: 壁が少し先なら「そこまでの短い経路」を出して減速する。
    近すぎて min_reach も取れないときだけ「経路なし」を返し、
    BT が反応制御 (wall_follow で曲がる) へ落ちる。
    """
    def wall_at(d):
        g = LocalGrid()
        g.clear()
        for j in range(-12, 13):
            g.add_point(d, j * 0.05, 0.04)
        g.finish()
        return g

    # ① 0.9m 先の壁: 短い経路は取れる (= 減速して近づく)
    g = wall_at(0.9)
    best, cands = plan(g.clearance_at, OFFSETS, 1.6, PARAMS)
    check(best is not None, '0.9m 先の壁: そこまでの経路は出す')
    check(best.reach < 1.0, '経路は壁の手前で打ち切られる', f'{best.reach:.2f}m')
    v = target_speed(best.curvature, best.clearance, best.reach, SPEED)
    check(v < SPEED['v_max'], '壁が近いので減速する', f'{v:.2f}m/s')

    # ② 0.35m 先の壁: min_reach すら取れない → 経路なし
    g2 = wall_at(0.35)
    best2, cands2 = plan(g2.clearance_at, OFFSETS, 1.6, PARAMS)
    check(best2 is None, '0.35m 先の壁: 経路なしを返す (反応制御へ譲る)')
    check(all(not c.feasible for c in cands2), '全候補が不採用')
    check(all(c.reach < 0.55 for c in cands2), '進める距離が min_reach 未満',
          f'{max(c.reach for c in cands2):.2f}m')


def test_narrow_offsets():
    """狭い道: 振り幅を絞った候補集合でも通れること。"""
    g = corridor_grid(half_width=0.20)
    narrow = [-0.18, -0.09, 0.0, 0.09, 0.18]
    best, _ = plan(g.clearance_at, narrow, 1.2, PARAMS)
    check(best is not None, '狭い道でも経路が見つかる')
    check(abs(best.offset) <= 0.09, '狭い道では中央寄りを選ぶ',
          f'offset={best.offset:+.2f}')


def test_desired_offset_gate():
    """矢印ゲート: 左指示 (+0.16) が経路に出る。"""
    g = corridor_grid(half_width=0.5)
    best, _ = plan(g.clearance_at, OFFSETS, 1.6, PARAMS, desired_offset=+0.16)
    check(best is not None and best.offset > 0.05,
          '指示された側へ寄せた経路を選ぶ', f'offset={best.offset:+.2f}')
    best_r, _ = plan(g.clearance_at, OFFSETS, 1.6, PARAMS, desired_offset=-0.16)
    check(best_r is not None and best_r.offset < -0.05,
          '逆側の指示なら逆へ寄せる', f'offset={best_r.offset:+.2f}')


def test_switch_penalty():
    """前回と同じ側を選び続ける (ふらつき抑制)。"""
    g = corridor_grid(half_width=0.5)
    best, _ = plan(g.clearance_at, OFFSETS, 1.6, PARAMS, desired_offset=0.0,
                   prev_offset=0.24)
    check(best.offset >= 0.0, '前回の側に引っ張られる', f'{best.offset:+.2f}')


def test_speed():
    # (曲率, 横クリアランス, 前方に進める距離)
    v_straight = target_speed(0.0, 0.5, 2.2, SPEED)
    v_curve = target_speed(3.0, 0.5, 2.2, SPEED)     # 半径 0.33m 相当
    v_ahead = target_speed(0.0, 0.5, 0.35, SPEED)    # 35cm 先で塞がる
    v_narrow = target_speed(0.0, 0.15, 2.2, SPEED)   # 狭いが前は open
    check(abs(v_straight - SPEED['v_max']) < 1e-6, '直線では上限速度',
          f'{v_straight:.2f}')
    check(v_curve < v_straight, '曲率が大きいと減速', f'{v_curve:.2f}')
    check(v_ahead < v_curve, '前が詰まっていると大きく減速', f'{v_ahead:.2f}')
    check(target_speed(0.0, 0.5, 0.19, SPEED) <= 0.01,
          '前方が停止距離を割ったら 0 を出す')
    check(0.0 < v_narrow < v_straight,
          '横が狭いだけなら減速はするが止まらない', f'{v_narrow:.2f}')


def test_end_slope():
    """終端の向き (参照コリドーの方向) が経路に反映されること。"""
    c0 = make_candidate(0.0, 1.6, end_slope=0.0)
    # 終端の傾きは解析値と比べたいので細かくサンプルする
    c1 = make_candidate(0.0, 1.6, end_slope=0.3, n=200)
    check(abs(c0.ys[-1]) < 1e-9 and abs(c1.ys[-1]) < 1e-9,
          '終端の横位置は end_slope に依らず offset のまま')
    # 終端の傾きが end_slope に一致する
    dy = (c1.ys[-1] - c1.ys[-2]) / (c1.xs[-1] - c1.xs[-2])
    check(abs(dy - 0.3) < 0.02, '終端の傾きが end_slope と一致', f'{dy:.3f}')
    check(c1.ys[8] < 0.0, '左へ向き直る経路は途中で右へ膨らむ',
          f'{c1.ys[8]:.3f}')
    steer, _ = pure_pursuit_steer(c1.xs, c1.ys, 0.5, 0.210, 0.42)
    check(steer < 0.0, '向き直りの初動は逆側の舵になる', f'{steer:+.3f}')


def test_arc_candidates():
    """円弧候補: 最小回転半径どおりに曲がれること。"""
    c = make_arc(1.7, 0.9)          # 曲率 1.7 → 半径 0.588m
    # 弧長 0.9m は 0.9*1.7 = 1.53rad ≒ 88度
    ang = math.atan2(c.ys[-1], c.xs[-1])
    check(c.ys[-1] > 0.35, '左曲がりの弧は左へ出る', f'y={c.ys[-1]:.2f}')
    check(0.5 < ang < 0.9, '弧の終端方位が 30-50 度付近', f'{math.degrees(ang):.0f}deg')
    c0 = make_arc(0.0, 1.0)
    check(abs(c0.ys[-1]) < 1e-9 and abs(c0.xs[-1] - 1.0) < 1e-9,
          '曲率 0 は直線')


def test_arc_hairpin():
    """
    ヘアピン: 直進方向が塞がっていて左が開いている状況。

    多項式候補 (終端が車体と平行) では曲がりきれないが、円弧候補なら
    曲がって抜けられる。①トンネルの八角コーナーがこの形。
    """
    g = LocalGrid()
    g.clear()
    # 正面 0.7m に壁 (左側 y>0.15 だけ開いている)、右は側壁
    for j in range(-14, 4):
        g.add_point(0.7, j * 0.05, 0.04)
    for i in range(0, 15):
        g.add_point(i * 0.05, -0.35, 0.04)
    g.finish()

    KS = [k * 0.2429 for k in range(-7, 8)]      # ±1.7 を 15 分割
    best_arc, cands = plan_arcs(g.clearance_at, KS, 0.9, PARAMS)
    check(best_arc is not None, '円弧候補ならヘアピンでも経路が出る')
    if best_arc:
        check(best_arc.curvature > 0.3, '開いている左へ曲がる',
              f'k={best_arc.curvature:+.2f}')
    best_poly, _ = plan(g.clearance_at, OFFSETS, 0.9, PARAMS)
    check(best_poly is None or abs(best_poly.offset) < 0.45,
          '多項式候補では曲がりきれない (比較)',
          'None' if best_poly is None else f'{best_poly.offset:+.2f}')


def test_arc_reference_tracking():
    """参照走路 (測距から抽出した中心線) に沿う弧を選ぶこと。"""
    g = corridor_grid(half_width=0.6)
    ref_left = [(0.3, 0.10), (0.6, 0.22), (0.9, 0.36)]      # 左へ曲がる走路
    KS = [k * 0.2429 for k in range(-7, 8)]
    best, _ = plan_arcs(g.clearance_at, KS, 0.9, PARAMS, reference=ref_left)
    check(best is not None and best.curvature > 0.1,
          '参照が左へ曲がっていれば左の弧を選ぶ',
          f'k={best.curvature:+.2f}')
    ref_right = [(x, -y) for x, y in ref_left]
    best_r, _ = plan_arcs(g.clearance_at, KS, 0.9, PARAMS, reference=ref_right)
    check(best_r is not None and best_r.curvature < -0.1,
          '参照が右へ曲がっていれば右の弧', f'k={best_r.curvature:+.2f}')


def test_pure_pursuit():
    c = make_candidate(+0.2, 1.6)
    steer, tgt = pure_pursuit_steer(c.xs, c.ys, 0.5, 0.210, 0.42)
    check(steer > 0.0, '左へ寄せる経路には左舵', f'{steer:+.3f}rad')
    c2 = make_candidate(-0.2, 1.6)
    steer2, _ = pure_pursuit_steer(c2.xs, c2.ys, 0.5, 0.210, 0.42)
    check(steer2 < 0.0, '右へ寄せる経路には右舵', f'{steer2:+.3f}rad')
    straight = make_candidate(0.0, 1.6)
    s3, _ = pure_pursuit_steer(straight.xs, straight.ys, 0.5, 0.210, 0.42)
    check(abs(s3) < 1e-9, '直線経路では舵中立')


def test_controller_copy_matches():
    """path_follow_controller に複製した Pure Pursuit が本体と一致すること。"""
    try:
        from path_follow_controller import pure_pursuit_steer as ctrl_pp
    except Exception as e:                       # noqa: BLE001
        check(False, 'path_follow_controller の Pure Pursuit を読み込める', str(e))
        return
    ok = True
    for off in (-0.3, -0.1, 0.0, 0.15, 0.35):
        c = make_candidate(off, 1.6)
        a, _ = pure_pursuit_steer(c.xs, c.ys, 0.45, 0.210, 0.42)
        b, _ = ctrl_pp(c.xs, c.ys, 0.45, 0.210, 0.42)
        ok &= abs(a - b) < 1e-12
    check(ok, 'コントローラ側の複製が本体と一致する')


# =====================================================================
if __name__ == '__main__':
    test_straight()
    test_avoid_obstacle_left()
    test_avoid_obstacle_right()
    test_blocked()
    test_narrow_offsets()
    test_desired_offset_gate()
    test_switch_penalty()
    test_speed()
    test_end_slope()
    test_arc_candidates()
    test_arc_hairpin()
    test_arc_reference_tracking()
    test_pure_pursuit()
    test_controller_copy_matches()
    print()
    if FAILS:
        print(f'=== {len(FAILS)} 件失敗: {FAILS} ===')
        sys.exit(1)
    print('=== 全テスト成功 ===')
