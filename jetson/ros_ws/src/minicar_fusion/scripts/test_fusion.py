#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
フュージョンの単体テスト (ROS 不要)。

    python3 test_fusion.py

検証する性質:
  - ジャイロ積分だけではバイアスぶんドリフトする / EKF は地磁気で戻す
  - 地磁気が擾乱したとき (残差が大きい) は棄却してヨーが飛ばない
  - ハードアイアンを走行中に推定できる
  - スリップ率と融合速度
  - 占有格子: ビーム/点の書き込み、クリアランス、前方空き
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
SIM_SCRIPTS = os.path.normpath(
    os.path.join(HERE, '..', '..', 'minicar_sim', 'scripts'))
sys.path.insert(0, HERE)

from fusion_ekf import YawEkf, HardIron, mag_heading, blend_speed, wrap_pi
from local_grid import LocalGrid

FAILS = []


def check(cond, label, detail=''):
    if cond:
        print(f'[OK  ] {label}')
    else:
        print(f'[FAIL] {label}  {detail}')
        FAILS.append(label)


# =====================================================================
def test_gyro_drift_vs_ekf():
    """バイアス 0.7deg/s を 60 秒。素の積分はずれ、EKF は地磁気で戻す。"""
    dt = 0.02
    bias = math.radians(0.7)
    true_yaw = 0.0
    raw_yaw = 0.0
    ekf = YawEkf()
    for k in range(int(60.0 / dt)):
        # 実際のヨーレート: ゆっくり左右に振る
        w = 0.6 * math.sin(k * dt * 0.25)
        true_yaw = wrap_pi(true_yaw + w * dt)
        meas = w + bias
        raw_yaw = wrap_pi(raw_yaw + meas * dt)
        ekf.predict(meas, dt)
        if k % 5 == 0:                      # 10Hz で地磁気更新
            ekf.update_heading(true_yaw, max_innovation=math.radians(35))
    raw_err = abs(wrap_pi(raw_yaw - true_yaw))
    ekf_err = abs(wrap_pi(ekf.yaw - true_yaw))
    bias_err = abs(ekf.bias - bias)
    print(f'       素の積分誤差={math.degrees(raw_err):.1f}deg / '
          f'EKF誤差={math.degrees(ekf_err):.2f}deg / '
          f'バイアス推定誤差={math.degrees(bias_err):.3f}deg/s')
    check(raw_err > math.radians(20), '素のジャイロ積分は 60 秒で 20 度以上ドリフトする',
          f'{math.degrees(raw_err):.1f}deg')
    check(ekf_err < math.radians(3), 'EKF は誤差 3 度以内に収める',
          f'{math.degrees(ekf_err):.2f}deg')
    check(bias_err < math.radians(0.15), 'ジャイロバイアスを 0.15deg/s 以内で推定',
          f'{math.degrees(bias_err):.3f}deg/s')


def test_mag_disturbance_rejected():
    """擾乱で 90 度飛んだ地磁気を入れてもヨーが引きずられないこと。"""
    ekf = YawEkf()
    for _ in range(200):
        ekf.predict(0.0, 0.02)
        ekf.update_heading(0.0, max_innovation=math.radians(35))
    before = ekf.yaw
    used = [ekf.update_heading(math.radians(90), max_innovation=math.radians(35))
            for _ in range(20)]
    check(not any(used), '残差 90 度の地磁気は全て棄却される')
    check(abs(wrap_pi(ekf.yaw - before)) < math.radians(0.5),
          '棄却したのでヨーは動かない')


def test_hard_iron():
    """オフセット (1.5, -2.0) uT を一周ぶんの観測から推定できること。"""
    hi = HardIron()
    for k in range(720):
        h = math.radians(k * 0.5)
        bx = 46.0 * math.cos(h) + 1.5
        by = 46.0 * math.sin(h) - 2.0
        hi.add(bx, by)
    ox, oy = hi.offset
    check(hi.ready, 'ハードアイアン推定が有効になる')
    check(abs(ox - 1.5) < 0.6 and abs(oy + 2.0) < 0.6,
          'ハードアイアンを 0.6uT 以内で推定', f'({ox:.2f}, {oy:.2f})')


def test_mag_heading_convention():
    """車体が +30 度を向いたときの磁場から方位が復元できること。"""
    yaw = math.radians(30.0)
    bx = 46.0 * math.cos(yaw)
    by = -46.0 * math.sin(yaw)
    check(abs(wrap_pi(mag_heading(bx, by) - yaw)) < 1e-6,
          '磁場ベクトル → 方位の符号が正しい')


def test_speed_blend():
    """低μでの空転: 車輪 2.0 / 対地 1.4 → スリップ 0.3 付近。"""
    slip = 0.0
    speed = 0.0
    for _ in range(30):
        speed, slip = blend_speed(2.0, 1.4, True, slip)
    check(abs(slip - 0.3) < 0.05, 'スリップ率を 0.3 付近で推定', f'{slip:.3f}')
    check(1.35 < speed < 1.65, '融合速度は対地速度寄り', f'{speed:.2f}')
    # 対地速度が途切れたら直前のスリップで車輪速を補正する
    speed2, slip2 = blend_speed(2.0, 0.0, False, slip)
    check(abs(speed2 - 2.0 * (1.0 - slip)) < 1e-6,
          '対地速度が無いときは直前のスリップで補正')


# =====================================================================
def test_grid_basic():
    """幅 0.6m の廊下を左右 ToF で入れたとき、中心のクリアランスが 0.3m。"""
    g = LocalGrid()
    g.clear()
    g.add_ray(math.pi / 2, 0.30, 1.3, 0.04)     # 左壁
    g.add_ray(-math.pi / 2, 0.30, 1.3, 0.04)    # 右壁
    g.finish()
    c = g.clearance_at(0.0, 0.0)
    check(0.22 < c < 0.32, '廊下中心のクリアランスが左右壁までの距離になる',
          f'{c:.3f}m')


def test_grid_front_obstacle():
    """前方 1.0m の障害物を超音波で入れたら free_ahead が 1.0m 付近。"""
    g = LocalGrid()
    g.clear()
    g.add_ray(0.0, 1.0, 4.0, 0.10)
    g.finish()
    fa = g.free_ahead(0.0)
    check(0.85 < fa < 1.02, '前方の空き距離が障害物手前で止まる', f'{fa:.2f}m')


def test_grid_scan_and_point():
    """LiDAR スキャン一括投入と、他車の点。"""
    import numpy as np
    g = LocalGrid()
    g.clear()
    angles = np.linspace(-math.pi / 2, math.pi / 2, 181)
    ranges = np.full(181, 1.2)
    g.add_scan(angles, ranges, 20.0, 0.03, stride=1)
    g.add_point(0.8, 0.0, 0.14)                 # 前方の他車
    g.finish()
    # 原点の最近傍は前方 0.8m の他車 (半径 0.14 で膨らませてある)
    c0 = g.clearance_at(0.0, 0.0)
    check(0.60 < c0 < 0.72, '原点のクリアランスは他車までの距離になる', f'{c0:.2f}m')
    # 他車を避けた横は、スキャンの当たり (半径 1.2m) まで空いている
    c_side = g.clearance_at(0.5, 0.45)
    check(c_side > 0.30, '避ける側の横は空いている', f'{c_side:.2f}m')
    fa = g.free_ahead(0.0)
    check(0.55 < fa < 0.75, '他車の手前で前方距離が詰まる', f'{fa:.2f}m')
    check(g.clearance_at(0.8, 0.0) < 0.02, '他車セルはクリアランス 0')


def test_grid_camera_corridor():
    """カメラのコリドー (幅0.6m, 中心が左に0.1m) を壁として入れる。"""
    g = LocalGrid()
    g.clear()
    g.add_corridor(0.30, -0.10, 0.0, length=1.5)   # cte=-0.1 → 中心は左 +0.1
    g.finish()
    c_center = g.clearance_at(0.5, 0.10)
    c_wall = g.clearance_at(0.5, 0.40)
    check(c_center > 0.25, 'コリドー中心は空いている', f'{c_center:.2f}m')
    check(c_wall < 0.05, 'コリドー端は塞がっている', f'{c_wall:.2f}m')


# =====================================================================
# スキャンマッチング (自己位置補正)
# =====================================================================
def _sim_scan(walls, pose, n=270, fov=math.radians(270), max_range=20.0):
    """コース壁に対するレイキャストで LiDAR スキャンを合成する。"""
    sys.path.insert(0, SIM_SCRIPTS)
    from course import raycast_multi
    import numpy as np
    x, y, th = pose
    ang = np.linspace(-fov / 2, fov / 2, n)
    r = raycast_multi(np.asarray(walls, float), x, y, th + ang, max_range)
    return ang, r


def test_scan_match():
    """
    既知の壁地図に対して、ずれた初期姿勢からスキャンを合わせられるか。

    推測航法のドリフトを模して (0.25m, -0.18m, 6度) ずらした初期姿勢を与え、
    真値へ戻せることを確認する。
    """
    sys.path.insert(0, SIM_SCRIPTS)
    from course import WALLS_M, default_course
    from scan_match import DistanceField, ScanMatcher, scan_to_points
    import numpy as np

    course = default_course(True)
    field = DistanceField(WALLS_M, res=0.02)
    matcher = ScanMatcher(field)

    errs_before, errs_after, yaw_after, fits = [], [], [], []
    for k in (5, 40, 90, 140, 200, 300, 380, 440):
        x, y = course.center[k % len(course.center)]
        nx, ny = course.center[(k + 1) % len(course.center)]
        th = math.atan2(ny - y, nx - x)
        ang, r = _sim_scan(WALLS_M, (x, y, th))
        pts = scan_to_points(ang, r, 20.0, stride=3)
        # ドリフトを模した初期姿勢
        p0 = (x + 0.25, y - 0.18, th + math.radians(6.0))
        p1, cost, fit = matcher.search(p0, pts)
        errs_before.append(math.hypot(0.25, 0.18))
        errs_after.append(math.hypot(p1[0] - x, p1[1] - y))
        yaw_after.append(abs(wrap_pi(p1[2] - th)))
        fits.append(fit)

    import numpy as np
    eb, ea = np.mean(errs_before), np.mean(errs_after)
    ya = math.degrees(np.mean(yaw_after))
    print(f'       位置誤差 {eb:.3f}m → {ea:.3f}m / ヨー誤差 {ya:.2f}deg / '
          f'適合度 {np.mean(fits):.2f}')
    check(ea < 0.06, 'スキャンマッチで位置誤差を 6cm 未満に詰める', f'{ea:.3f}m')
    check(ya < 2.0, 'ヨー誤差を 2 度未満に詰める', f'{ya:.2f}deg')
    check(np.mean(fits) > 0.6, '適合度が十分高い', f'{np.mean(fits):.2f}')


def test_scan_match_rejects_bad():
    """全く違う場所のスキャンには低い適合度を返すこと (誤補正の防止)。"""
    sys.path.insert(0, SIM_SCRIPTS)
    from course import WALLS_M, default_course
    from scan_match import DistanceField, ScanMatcher, scan_to_points
    course = default_course(True)
    field = DistanceField(WALLS_M, res=0.02)
    matcher = ScanMatcher(field)
    x, y = course.center[100]
    th = 0.0
    ang, r = _sim_scan(WALLS_M, (x, y, th))
    pts = scan_to_points(ang, r, 20.0, stride=3)
    # 2m ずれた初期姿勢 (探索範囲外) では合わない
    p1, cost, fit = matcher.search((x + 2.0, y + 1.5, th + 1.0), pts)
    check(fit < 0.5, '遠すぎる初期姿勢では適合度が低い (誤補正を防ぐ)', f'{fit:.2f}')


def test_scan_match_wide():
    """
    他車に押されて 0.5〜2 m ずれた自己位置を、広域探索 (再位置決め) で取り戻せるか。

    sensor_fusion と同じ採否 (適合度 0.75 以上・2 番目との差 0.15 以上) で、
    コース一周の各点について「正しく採用 / 誤って採用 / 曖昧で保留」を数える。
    誤って採用は 0 でなければならない (ずれた位置へ飛ぶと逆走する)。
    """
    sys.path.insert(0, SIM_SCRIPTS)
    from course import WALLS_M, default_course
    from scan_match import DistanceField, ScanMatcher, scan_to_points
    import random
    course = default_course(True)
    matcher = ScanMatcher(DistanceField(WALLS_M, res=0.02))
    rnd = random.Random(1)
    ok = wrong = amb = 0
    for k in range(0, len(course.center), 7):
        x, y = course.center[k]
        nx, ny = course.center[(k + 1) % len(course.center)]
        th = math.atan2(ny - y, nx - x)
        ang, r = _sim_scan(WALLS_M, (x, y, th), n=360, max_range=12.0)
        pts = scan_to_points(ang, r, 12.0, stride=8)
        pts_fine = scan_to_points(ang, r, 12.0, stride=4)
        e = rnd.uniform(0.5, 2.0)
        a = rnd.uniform(0.0, 2.0 * math.pi)
        p0 = (x + e * math.cos(a), y + e * math.sin(a),
              th + math.radians(rnd.uniform(-15.0, 15.0)))
        cands = matcher.search_wide(p0, pts, pts_fine)
        (bx, by, _), _, bfit = cands[0]
        fit2 = cands[1][2] if len(cands) > 1 else 0.0
        if bfit < 0.75 or bfit - fit2 < 0.15:
            amb += 1
        elif math.hypot(bx - x, by - y) < 0.10:
            ok += 1
        else:
            wrong += 1
    n = ok + wrong + amb
    print(f'       {n} 点: 正しく採用 {ok} / 誤って採用 {wrong} / 曖昧で保留 {amb}')
    check(wrong == 0, '広域探索は誤った位置を採用しない', f'{wrong} 件')
    check(ok >= 0.9 * n, '広域探索で 9 割以上の点を取り戻す', f'{ok}/{n}')


def test_scan_match_wide_yaw():
    """
    強い衝突の後のように、位置はほぼ合っていて向きだけ 25〜50 度ずれた自己位置を、
    向きを広げた探し方 (sensor_fusion の reloc_wide_*: ±60 度・1.0 m・適合度 0.85) で取り戻せるか。
    位置が 0.5〜2 m ずれた場面 (1.0 m の外) で、誤った位置を採らないことも確かめる。
    """
    sys.path.insert(0, SIM_SCRIPTS)
    from course import WALLS_M, default_course
    from scan_match import DistanceField, ScanMatcher, scan_to_points
    import random
    course = default_course(True)
    matcher = ScanMatcher(DistanceField(WALLS_M, res=0.02))

    def run(kind, seed, step):
        rnd = random.Random(seed)
        ok = wrong = amb = 0
        for k in range(0, len(course.center), step):
            x, y = course.center[k]
            nx, ny = course.center[(k + 1) % len(course.center)]
            th = math.atan2(ny - y, nx - x)
            ang, r = _sim_scan(WALLS_M, (x, y, th), n=360, max_range=12.0)
            pts = scan_to_points(ang, r, 12.0, stride=8)
            pts_fine = scan_to_points(ang, r, 12.0, stride=4)
            if kind == 'yaw':
                e = rnd.uniform(0.0, 0.5)
                dyaw = math.radians(rnd.choice([-1, 1]) * rnd.uniform(25.0, 50.0))
            else:
                e = rnd.uniform(0.5, 2.0)
                dyaw = math.radians(rnd.uniform(-15.0, 15.0))
            a = rnd.uniform(0.0, 2.0 * math.pi)
            p0 = (x + e * math.cos(a), y + e * math.sin(a), th + dyaw)
            cands = matcher.search_wide(p0, pts, pts_fine, radius_m=1.0, yaw_range=1.05)
            (bx, by, bth), _, bfit = cands[0]
            fit2 = cands[1][2] if len(cands) > 1 else 0.0
            if bfit < 0.85 or bfit - fit2 < 0.15:
                amb += 1
            elif (math.hypot(bx - x, by - y) < 0.10
                  and abs(math.atan2(math.sin(bth - th), math.cos(bth - th))) < math.radians(5.0)):
                ok += 1
            else:
                wrong += 1
        return ok, wrong, amb

    ok, wrong, amb = run('yaw', 3, 9)
    n = ok + wrong + amb
    print(f'       向き 25〜50 度のずれ {n} 点: 正しく採用 {ok} / 誤って採用 {wrong} / 曖昧で保留 {amb}')
    check(wrong == 0, '向きを広げた探し方は誤った位置を採用しない (向きのずれ)', f'{wrong} 件')
    check(ok >= 0.9 * n, '向きを広げた探し方で 9 割以上を取り戻す', f'{ok}/{n}')
    ok, wrong, amb = run('pos', 1, 7)
    print(f'       位置 0.5〜2 m のずれ {ok + wrong + amb} 点: 正しく採用 {ok} / 誤って採用 {wrong} / 曖昧で保留 {amb}')
    check(wrong == 0, '向きを広げた探し方は、探索半径の外の大きな位置のずれでも誤った位置を採用しない', f'{wrong} 件')


# =====================================================================
def test_pose_confidence():
    print('\n[位置が怪しいか: 確かめてから進んだ距離]')
    from pose_confidence import PoseConfidence
    c = PoseConfidence(speed_err=0.05, err_limit_m=0.15)          # 3 m まで信じる
    check(not c.sure(0.0), '一度も確かめていなければ怪しい')
    c.on_match(0.8, 0.0, 0.01, 1.0)
    check(not c.sure(1.0), '前後が決まらない照合では、点数が高くても確かめたことにしない')
    c.on_match(0.8, 0.002, 0.03, 1.0)
    check(c.sure(3.9) and not c.sure(4.1), '確かめてから 3 m を超えたら怪しい')
    c.on_match(0.8, 0.002, 0.15, 3.0)
    check(c.sure(3.9) and not c.sure(4.1), '直しが 10〜20 cm の照合では、延ばしも取り消しもしない')
    c.on_match(0.8, 0.002, 0.25, 3.5)
    check(not c.sure(3.5), '直しが 20 cm 以上なら、すぐ怪しい')
    c.on_match(0.8, 0.002, 0.02, 3.6)
    check(c.sure(3.6), '次に確かめたら戻る')
    c.lose()
    check(not c.sure(3.6), '置き直し・再位置決めの直後は怪しい')
    d = PoseConfidence()
    d.on_match(0.8, 0.0008, 0.01, 0.0)
    check(not d.sure(0.0), '前後の決まりやすさが 0.001 未満なら、確かめたことにしない')
    d.on_match(0.8, 0.002, 0.01, 0.0)
    d.on_match(0.8, 0.0008, 0.25, 0.0)
    check(not d.sure(0.0), '合格点に届かない照合でも、直しが 20 cm 以上なら怪しいに戻す (見張りは弱くしない)')
    d.on_match(0.8, 0.002, 0.01, 0.0)
    check(d.sure(0.59) and not d.sure(0.61), '既定では、確かめてから 0.6 m まで信じる')
    d.on_view(0.9, 9)
    check(d.sure(0.0), '数えられる線が 10 本未満なら、景色では判定しない')
    d.on_view(0.30, 60)
    check(d.sure(0.0), '食い違いがちょうど 3 割なら、まだ確か')
    d.on_view(0.31, 60)
    check(not d.sure(0.0), '食い違いが 3 割を超えたら、すぐ怪しい')
    e = PoseConfidence(speed_err=0.14, min_gain=0.0005, view_bad_ratio=0.0)
    e.on_match(0.8, 0.0008, 0.01, 0.0)
    e.on_view(1.0, 80)
    check(e.sure(1.07) and not e.sure(1.08), '0.14 / 0.0005 / 0 にすると、変更前と同じ判定')


def test_view_mismatch():
    print('\n[前の景色が地図と違うか]')
    import numpy as np
    from pose_confidence import view_mismatch
    W = np.array([(2.0, -5.0, 2.0, 5.0), (-5.0, 0.6, 2.0, 0.6), (-5.0, -0.6, 2.0, -0.6)])   # 正面 2 m の壁と、左右 0.6 m の壁

    def scan(x, ang):
        r = np.full(ang.size, np.inf)
        c, s_ = np.cos(ang), np.sin(ang)
        with np.errstate(divide='ignore', invalid='ignore'):
            f = np.where(c > 1e-6, (2.0 - x) / c, np.inf)
            g = np.where(np.abs(s_) > 1e-6, 0.6 / np.abs(s_), np.inf)
        return np.minimum(np.minimum(r, f), g)
    for name, ang in (('前だけ 0.25 度おき', np.radians(np.arange(-95, 95.01, 0.25))), ('A1M8 の 1 周 0.5 度おき', np.radians(np.arange(-180, 180, 0.5)))):
        b, n = view_mismatch(W, 0.0, 0.0, 0.0, ang, scan(0.0, ang))
        check(b == 0.0 and 75 <= n <= 82, f'{name}: 合っていれば 0、約 80 本', f'{b:.2f} {n} 本')
        b, n = view_mismatch(W, 0.4, 0.0, 0.0, ang, scan(0.0, ang))
        check(b > 0.3, f'{name}: 前へ 40 cm 間違っていれば 3 割を超える', f'{b:.2f}')
    r = scan(0.0, ang)
    r[:] = np.inf
    check(view_mismatch(W, 0.0, 0.0, 0.0, ang, r) == (0.0, 0), '値が返らない線は数えない')
    check(view_mismatch(W + np.array([9.0, 0, 9.0, 0]), 0.0, 0.0, 0.0, np.radians(np.arange(-3, 4, 1.0)), np.full(7, 2.0))[1] == 0, '地図の壁が 3.8 m より遠い線は数えない')


def test_grid_moved_origin():
    print('\n[格子: 測った時の位置から進んだぶん、壁が近くなる]')
    import numpy as np
    a = np.radians(np.arange(-90, 91, 0.5))
    r = 1.5 / np.maximum(np.cos(a), 1e-3)                         # 正面 1.5 m の壁
    for back, want in ((0.0, 1.5), (0.4, 1.1)):
        g = LocalGrid()
        g.add_scan(a, r, 12.0, origin_x=-back)
        g.finish()
        d = g.free_ahead(0.0)
        check(abs(d - want) < 0.08, f'{back:.1f} m 進んだあとの正面の空き', f'{d:.2f} m')


def test_oncoming():
    print('[向かってくる車: A1M8 の 7.2 回/秒で 3 回目に見つける]')
    import numpy as np
    from oncoming import OncomingDetector
    a = np.radians(np.arange(-180, 180, 1.0))
    far = lambda x, y: np.full(np.shape(x), 9.0)                      # 近くに壁が無い

    def run(v_own, v_car, x0=4.0, behind=False):
        det = OncomingDetector()
        for k in range(5):
            t = k / 7.2
            x = v_own * t
            cx = (-x0 + v_car * t) if behind else (x0 - v_car * t)
            r = np.full(a.size, np.inf)
            th = np.arctan2(0.095, abs(cx - x))
            hit = np.abs(np.angle(np.exp(1j * (a - (np.pi if behind else 0.0))))) <= th
            r[hit] = abs(cx - x)
            out = det.on_scan(t, a, r, (x, 0.0), far, 0.0)
            if out:
                return k + 1, out
        return None
    hit = run(1.0, 2.0)
    check(hit is not None and hit[0] == 3 and abs(hit[1][1] - 2.0) < 0.2, '向かってくる 2 m/s', str(hit))
    check(run(2.0, 0.0) is None, '止まった車は数えない')
    check(run(2.0, -1.0) is None, '先を行く遅い車は数えない')
    check(run(0.0, 2.0, 3.5, behind=True) is None, '後ろから来る車は数えない')


if __name__ == '__main__':
    test_gyro_drift_vs_ekf()
    test_mag_disturbance_rejected()
    test_hard_iron()
    test_mag_heading_convention()
    test_speed_blend()
    test_grid_basic()
    test_grid_front_obstacle()
    test_grid_scan_and_point()
    test_grid_camera_corridor()
    test_scan_match()
    test_scan_match_rejects_bad()
    test_scan_match_wide()
    test_scan_match_wide_yaw()
    test_pose_confidence()
    test_view_mismatch()
    test_grid_moved_origin()
    test_oncoming()
    print()
    if FAILS:
        print(f'=== {len(FAILS)} 件失敗: {FAILS} ===')
        sys.exit(1)
    print('=== 全テスト成功 ===')


