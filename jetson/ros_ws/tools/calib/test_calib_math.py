#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tools/calib の計算部分の単体テスト (合成データ。ROS も実機も要らない)。

    cd jetson/ros_ws/tools/calib && python3 -m pytest -q test_calib_math.py
"""

import math
import os
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'minicar_fusion', 'scripts'))

import calib_common as cc        # noqa: E402
import calib_math as cm          # noqa: E402
from fusion_ekf import mag_heading as fusion_mag_heading   # noqa: E402  本物の fusion の定義と突き合わせる

RNG = np.random.default_rng(1)


# ---------------------------------------------------------------------
# 合成の地磁気
# ---------------------------------------------------------------------
B_H, B_V = 30.0, -34.5      # 日本付近: 水平 30 uT、鉛直 (上向きを正として) -34.5 uT (伏角約 49 度)


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def roty(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def rotx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


SOFT = np.array([[1.08, 0.05, 0.02], [0.05, 0.93, -0.03], [0.02, -0.03, 1.01]])
HARD_AK = np.array([12.0, -7.5, 20.0])     # AK8963 の軸での固定オフセット [uT]


def synth(yaws, tilts=None, decl_deg=10.0, mount=np.eye(3), noise=0.3, P=cm.P_AK8963):
    """地図座標の磁北の向き decl (地図の x から左回り) で、車体ヨー yaw の時の AK8963 の生の値 [uT]。

    imu_link = mount @ body (IMU の取付の傾き)。AK = P^T @ imu (P: AK → imu)。
    """
    d = math.radians(decl_deg)
    b_world = np.array([B_H * math.cos(d), B_H * math.sin(d), B_V])
    out = []
    for i, y in enumerate(yaws):
        R = rotz(y)
        if tilts is not None:
            R = R @ rotx(tilts[i][0]) @ roty(tilts[i][1])
        b_body = R.T @ b_world
        b_imu = mount @ b_body
        b_ak = P.T @ b_imu
        out.append(SOFT @ b_ak + HARD_AK + RNG.normal(0, noise, 3))
    return np.array(out)


def test_ellipse_level_rotation_recovers_heading_through_fusion():
    """水平に 2 周 → 楕円 → 補正後を本物の fusion の mag_heading + 偏角に通すと、地図のヨーに戻る。"""
    yaws = np.linspace(0, 4 * math.pi, 1500)
    mount = rotx(math.radians(2.0)) @ roty(math.radians(-3.0))   # IMU の取付が 3 度くらい傾いている
    raw = synth(yaws, mount=mount)
    cal, info = cm.calibrate_mag(raw, model='auto', P=cm.P_AK8963)
    assert info['model'] == 'ellipse'
    q, mean = cm.mag_quality(raw, cal)
    assert q < 1.5, q                          # 補正後の水平の大きさのばらつき [%]
    assert abs(mean - B_H) < 1.5               # 大きさ (uT) を保つ (mag_nominal_ut に使う)
    C = cal.apply(raw)
    h = np.array([fusion_mag_heading(x, y) for x, y in C[:, :2]])
    # 偏角を測る (地図の 0 度に置いた所)
    decl = cm.declination_from_poses([0.0], [C[0, 0]], [C[0, 1]])['decl_deg']
    err = np.degrees(cm.wrap_pi(h + math.radians(decl) - yaws))
    assert np.percentile(np.abs(err), 95) < 2.0, np.percentile(np.abs(err), 95)


def test_axes_choice_by_gyro_slope():
    """AK8963 の軸のまま (並べ替え無し) だと方位がジャイロと逆に回り、データシートの並べ替えなら +1。"""
    t = np.linspace(0, 40, 2000)
    yaws = 4 * math.pi * t / 40
    raw = synth(yaws)
    gz = np.gradient(yaws, t) + 0.01           # 少しのバイアス入り
    slopes = {}
    for name, P in (('ak', cm.P_AK8963), ('id', cm.P_IDENT)):
        cal, _ = cm.calibrate_mag(raw, model='ellipse', P=P)
        C = cal.apply(raw)
        sl, rot = cm.gyro_slope(t, cm.mag_heading(C[:, 0], C[:, 1]), t, gz, bias=0.01)
        slopes[name] = sl
    assert abs(slopes['ak'] - 1.0) < 0.05, slopes
    assert abs(slopes['id'] + 1.0) < 0.05, slopes


def test_choose_axes_with_node_remap():
    """mpu9250_node がそろえた後の /imu/mag_raw (= imu_link の軸) なら 'none'、そろえていなければ 'swap'。"""
    import mag_calib
    t = np.linspace(0, 40, 1500)
    yaws = 4 * math.pi * t / 40
    gz = np.gradient(yaws, t)
    aligned = synth(yaws, P=np.eye(3))                 # mag_axis_remap='ak8963' の出力
    P, name, sl, _ = mag_calib.choose_axes(aligned, 'auto', t, t, gz, 0.0, None)
    assert name == 'none' and abs(sl - 1) < 0.05
    unaligned = synth(yaws, P=cm.P_AK8963)             # 並べ替えていない AK8963 (remap='none' の頃)
    P, name, sl, _ = mag_calib.choose_axes(unaligned, 'auto', t, t, gz, 0.0, None)
    assert name == 'swap' and abs(sl - 1) < 0.05


def test_sim_style_body_frame_picks_identity():
    """sim の /imu/mag は既に車体座標 (z 一定)。identity を選べること。"""
    yaws = np.linspace(0, 4 * math.pi, 800)
    raw = synth(yaws, P=np.eye(3))
    t = np.linspace(0, 30, 800)
    gz = np.gradient(yaws, t)
    cal, _ = cm.calibrate_mag(raw, model='ellipse', P=cm.P_IDENT)
    C = cal.apply(raw)
    sl, _ = cm.gyro_slope(t, cm.mag_heading(C[:, 0], C[:, 1]), t, gz)
    assert abs(sl - 1) < 0.05


def test_ellipsoid_3d():
    n = 3000
    yaws = RNG.uniform(-math.pi, math.pi, n)
    tilts = RNG.uniform(-1.2, 1.2, (n, 2))
    raw = synth(yaws, tilts=tilts)
    cal, info = cm.calibrate_mag(raw, model='auto', P=cm.P_AK8963, level_up=np.array([0, 0, 1.0]))
    assert info['model'] == 'ellipsoid'
    q, mean = cm.mag_quality(raw, cal)
    assert q < 1.0, q
    assert abs(mean - math.hypot(B_H, B_V)) < 1.5
    # hard-iron (AK の軸) が戻る。soft-iron に対称でない成分が無いので中心は真の HARD_AK
    assert np.allclose(cal.offset_ut, HARD_AK, atol=0.6), cal.offset_ut


def test_fit_ellipsoid_exact():
    """ノイズ無しの楕円体で中心・球化が正確。"""
    u = RNG.normal(size=(500, 3))
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    A = np.array([[1.2, 0.1, 0], [0.1, 0.8, 0.05], [0, 0.05, 1.0]])
    c0 = np.array([5.0, -3.0, 2.0])
    X = (u * 40.0) @ A.T + c0
    c, W, R = cm.fit_ellipsoid(X)
    assert np.allclose(c, c0, atol=1e-6)
    r = np.linalg.norm((X - c) @ W.T, axis=1)
    assert np.std(r) / np.mean(r) < 1e-6
    assert abs(np.linalg.det(W) - 1.0) < 1e-6


def test_mag_yaml_matches_mpu9250_node_formula():
    """書き出す yaml を mpu9250_node と同じ式 (T 単位) で当てると cal.apply と一致する。"""
    import mag_calib
    yaws = np.linspace(0, 4 * math.pi, 600)
    raw = synth(yaws)
    cal, info = cm.calibrate_mag(raw, model='ellipse', P=cm.P_AK8963)
    text = mag_calib.mag_yaml_text(cal, info['model'], 'none (mag_axis_remap: ak8963)', 1.0, 12, 2.0, 30.0, 30.0, info)
    c = yaml.safe_load(text)
    off = np.array(c['mag_offset'], dtype=float)
    S = np.array(c['mag_softiron_matrix'], dtype=float)
    assert off.shape == (3,) and S.shape == (3, 3)
    mag_T = raw[5] * 1e-6                       # /imu/mag_raw は [T]
    corr_T = S.dot(mag_T - off)                 # mpu9250_node._publish_mag
    assert np.allclose(corr_T * 1e6, cal.apply(raw[5:6])[0], atol=1e-3)


def test_heading_coverage_and_declination_mirror():
    assert cm.heading_coverage(np.linspace(0, 2 * math.pi, 100)) == 12
    assert cm.heading_coverage(np.linspace(0, math.pi, 100)) <= 7
    decl = math.radians(-7.0)
    yaws = np.radians([0, 90, 180, 270])
    # sim と同じ生成: bx = B cos(-(yaw - decl)), by = B sin(-(yaw - decl))
    bx = B_H * np.cos(-(yaws - decl))
    by = B_H * np.sin(-(yaws - decl))
    r = cm.declination_from_poses(yaws, bx, by)
    assert abs(r['decl_deg'] - (-7.0)) < 1e-6
    assert r['spread_deg'] < 1e-6
    assert abs(r['slope'] - 1) < 1e-6
    # fusion の式で確かめる: z = mag_heading + decl = yaw
    for y, x_, y_ in zip(yaws, bx, by):
        z = cm.wrap_pi(fusion_mag_heading(x_, y_) + math.radians(r['decl_deg']))
        assert abs(cm.wrap_pi(z - y)) < 1e-9
    # 鏡像 (by の符号が逆) は slope が負
    r2 = cm.declination_from_poses(yaws, bx, -by)
    assert r2['slope'] < 0
    assert r2['spread_deg'] > 30


def test_disturbance():
    base = np.tile([30.0, 0.0, -34.0], (50, 1))
    loaded = np.tile([30.0, 3.0, -34.0], (50, 1))
    d, dh, dhead = cm.disturbance(base, loaded)
    assert abs(d - 3) < 1e-9 and abs(dh - 3) < 1e-9
    assert abs(dhead - math.degrees(math.atan2(3, 30))) < 1e-9


# ---------------------------------------------------------------------
# IMU
# ---------------------------------------------------------------------
def test_tilt_and_imu_analyze():
    import imu_calib
    g = 9.80665
    roll, pitch = math.radians(3.0), math.radians(-2.0)
    a = np.array([-g * math.sin(pitch), g * math.cos(pitch) * math.sin(roll), g * math.cos(pitch) * math.cos(roll)])
    r, p = cm.tilt_from_accel(a)
    assert abs(r - 3.0) < 1e-9 and abs(p + 2.0) < 1e-9
    n = 3000
    t = np.arange(n) / 100.0
    imu = np.column_stack([t, RNG.normal(0, 0.002, (n, 3)), a * 0.905 + RNG.normal(0, 0.03, (n, 3))])
    res, warns, upd = imu_calib.analyze(imu, None, None, {'still_gyro_sd': 0.01, 'still_accel_sd': 0.15}, False)
    assert any('accel_calib.py' in w for w in warns)          # ノルム 0.905 g → 6 面較正を促す
    assert any('取付の傾き' in w for w in warns)
    assert not upd
    # 上下逆
    imu2 = imu.copy()
    imu2[:, 6] *= -1
    imu2[:, 4:7] /= 0.905
    _, w2, _ = imu_calib.analyze(imu2, None, None, {}, True)
    assert any('上下逆' in w for w in w2)
    # 残りのバイアス → ドリフトの警告
    imu3 = imu.copy()
    imu3[:, 3] += 0.01
    imu3[:, 4:7] /= 0.905
    res3, w3, _ = imu_calib.analyze(imu3, None, None, {}, True)
    assert abs(res3['yaw_drift_deg_per_min_gyro'] - math.degrees(0.01) * 60) < 1.0
    assert any('残りのバイアス' in w for w in w3)


def test_drift_rate():
    t = np.linspace(0, 60, 600)
    y = cm.wrap_pi(0.002 * t + 3.1)
    assert abs(cm.drift_rate(t, y) - 0.002) < 1e-6


# ---------------------------------------------------------------------
# LiDAR
# ---------------------------------------------------------------------
def synth_scan(mx, my, myaw, left_D=None, right_D=None, front_D=None, noise=0.004, res_deg=0.25):
    """base_link 座標の壁 (横 y=±D、前 x=front_D) をセンサ (mx, my, myaw) から見たスキャン。"""
    ang = np.radians(np.arange(-135, 135 + 1e-9, res_deg))
    r = np.full_like(ang, np.inf)
    for i, a in enumerate(ang):
        th = a + myaw
        dx, dy = math.cos(th), math.sin(th)
        best = np.inf
        if left_D is not None and dy > 1e-6:
            best = min(best, (left_D - my) / dy)
        if right_D is not None and dy < -1e-6:
            best = min(best, (-right_D - my) / dy)
        if front_D is not None and dx > 1e-6:
            best = min(best, (front_D - mx) / dx)
        if best < 10:
            r[i] = best + RNG.normal(0, noise)
    return ang, r


def test_lidar_mount_corner():
    import lidar_mount_calib as lmc
    mx, my, myaw = 0.12, -0.015, math.radians(1.5)
    ang, r = synth_scan(mx, my, myaw, left_D=0.35, front_D=0.80)
    ws = lmc.wall_fit(ang, r, 0.06, 90.0, 35.0, 2.0)
    wf = lmc.wall_fit(ang, r, 0.06, 0.0, 30.0, 3.0)
    m = cm.lidar_mount_from_walls(side=('left', ws['d'], ws['ang'], 0.35), front=(wf['d'], wf['ang'], 0.80))
    assert abs(m['yaw_rad'] - myaw) < math.radians(0.3), math.degrees(m['yaw_rad'])
    assert abs(m['y_m'] - my) < 0.004
    assert abs(m['x_m'] - mx) < 0.004


def test_lidar_mount_right_wall_with_outliers():
    import lidar_mount_calib as lmc
    mx, my, myaw = 0.10, 0.02, math.radians(-2.0)
    ang, r = synth_scan(mx, my, myaw, right_D=0.30)
    # 支柱のような外れ点
    k = (np.degrees(ang) > -80) & (np.degrees(ang) < -75)
    r[k] = 0.15
    ws = lmc.wall_fit(ang, r, 0.06, -90.0, 35.0, 2.0)
    m = cm.lidar_mount_from_walls(side=('right', ws['d'], ws['ang'], 0.30))
    assert abs(m['yaw_rad'] - myaw) < math.radians(0.3)
    assert abs(m['y_m'] - my) < 0.004


def test_front_wall_dist_for_wheel_scale():
    import wheel_scale_calib as wsc
    for yaw_deg in (0.0, 4.0):
        ang, r = synth_scan(0.0, 0.0, math.radians(yaw_deg), front_D=3.2, noise=0.01)
        d = wsc.front_wall_dist((ang[0], ang[1] - ang[0], 0.06, r))
        assert abs(d - 3.2) < 0.01, d               # 向きが少しずれても垂線の距離は同じ


# ---------------------------------------------------------------------
# 車輪・舵・スロットル
# ---------------------------------------------------------------------
def test_tire_diameter_and_radius():
    assert abs(cm.tire_diameter_from(5.0, 4.8, 0.060) - 0.0625) < 1e-12
    with pytest.raises(ValueError):
        cm.tire_diameter_from(5.0, 0.0, 0.06)
    L, delta = 0.21, 0.30
    R = L / math.tan(delta)
    v = np.full(40, 0.6) + RNG.normal(0, 0.01, 40)
    w = v / R
    Rm = cm.turn_radius(v, -w)                      # 右回り (負のヨーレート) でも半径は正
    assert abs(Rm - R) / R < 0.03
    assert abs(cm.steer_angle_from_radius(Rm, L) - delta) < 0.01


def test_detect_start():
    lv = list(range(1505, 1600, 5))
    sp = [0, 0, 0.02, 0.0, 0.3, 0, 0, 0.2, 0.4, 0.6, 0.8] + [1.0] * 8
    sp = sp[:len(lv)]
    assert cm.detect_start(lv, sp, 0.05) == lv[7]   # 0.3 の 1 段だけの跳ねは無視
    assert cm.detect_start(lv, [0] * len(lv), 0.05) is None


def test_pwm_mapping_roundtrip():
    p = cc.PwmParams({'steer_center_us': 1520, 'steer_left_us': 1880, 'steer_right_us': 1150,
                      'throttle_neutral_us': 1500, 'throttle_max_us': 1900, 'throttle_min_us': 1100}, 'test')
    for us in (1150, 1300, 1520, 1700, 1880):
        n, ok = p.steer_us_to_norm(us)
        assert ok and abs(p.steer_norm_to_us(n) - us) < 1e-9
    n, ok = p.steer_us_to_norm(1950)
    assert not ok and n == 1.0
    # サーボが逆向き (left < center) でも
    q = cc.PwmParams({'steer_center_us': 1500, 'steer_left_us': 1100, 'steer_right_us': 1900}, 't')
    n, ok = q.steer_us_to_norm(1200)
    assert ok and n > 0 and abs(q.steer_norm_to_us(n) - 1200) < 1e-9
    for us in (1100, 1450, 1500, 1530, 1900):
        n, ok = p.thr_us_to_norm(us)
        assert ok and abs(p.thr_norm_to_us(n) - us) < 1e-9


def test_actuator_caps():
    p = cc.PwmParams({}, 'test')
    a = cc.ActuatorBase(p, max_thr_norm=0.25, max_time_s=100)
    a.set_norm(steer=0.0, thr=0.9)
    assert a.thr_us == 1600                          # 0.25 × 400 us
    a.set_us(thr_us=1000)
    assert a.thr_us == 1400
    a.set_us(steer_us=2500)
    assert a.steer_us == cc.FW_US_MAX
    b = cc.ActuatorBase(p, max_thr_norm=0.25, max_time_s=-1)
    b.set_norm(steer=0.5, thr=0.2)                   # 時間切れ → 中立
    assert b.thr_us == p.thr_neutral and b.steer_us == p.steer_center


# ---------------------------------------------------------------------
# 測距
# ---------------------------------------------------------------------
def test_range_stats():
    n = 250
    t = np.arange(n) / 25.0
    r = 0.50 + 0.012 + RNG.normal(0, 0.003, n)
    r[::25] = np.inf                                 # 4 % 途切れ
    r[5:10] = 0.9                                    # 外れ 5 本
    st = cm.range_stats(t, r, true_m=0.5, expected_hz=25.0)
    assert abs(st['dropout_pct'] - 4.0) < 1e-9
    assert abs(st['offset_m'] - 0.012) < 0.002
    assert abs(st['outlier_pct'] - 2.0) < 0.5
    assert st['max_dropout_run'] == 1
    r2 = np.full(100, np.inf)
    r2[:3] = 0.3                                     # 何も無いのに 3 本
    st2 = cm.range_stats(np.arange(100) / 25.0, r2, max_range=1.3)
    assert abs(st2['false_pct'] - 3.0) < 1e-9
    a, b, rms = cm.linear_fit([0.2, 0.5, 1.0], [0.23, 0.53, 1.03])
    assert abs(a - 1) < 1e-9 and abs(b - 0.03) < 1e-9


# ---------------------------------------------------------------------
# yaml の書き換え
# ---------------------------------------------------------------------
def test_set_yaml_scalar_on_real_files():
    with open(cc.HW_PARAMS) as f:
        hw = f.read()
    new = cc.set_yaml_scalar(hw, 'steer_center_us', 1512, section='arduino_bridge')
    new = cc.set_yaml_scalar(new, 'tire_diameter_m', 0.06123, section='arduino_bridge')
    d = yaml.safe_load(new)['arduino_bridge']['ros__parameters']
    assert d['steer_center_us'] == 1512 and abs(d['tire_diameter_m'] - 0.0612) < 1e-12
    assert '# 直進' in new                           # コメントは残る
    assert len(new.splitlines()) == len(hw.splitlines())
    with pytest.raises(ValueError):
        cc.set_yaml_scalar(hw, 'no_such_key', 1)
    with open(cc.FUSION_YAML) as f:
        fu = f.read()
    new = cc.set_yaml_scalar(fu, 'mag_declination_deg', -7.3, section='sensor_fusion')
    new = cc.set_yaml_scalar(new, 'lidar_mount_yaw_rad', 0.0262, section='sensor_fusion')
    d = yaml.safe_load(new)['sensor_fusion']['ros__parameters']
    assert d['mag_declination_deg'] == -7.3 and d['lidar_mount_yaw_rad'] == 0.0262
    with open(cc.CONTROL_YAML) as f:
        ct = f.read()
    with pytest.raises(ValueError):                  # 3 か所ある → section 無しでは書かない
        cc.set_yaml_scalar(ct, 'max_steer_rad', 0.4)
    new = cc.set_yaml_scalar(ct, 'min_throttle_to_move', 0.07, section='cmd_arbiter')
    assert yaml.safe_load(new)['cmd_arbiter']['ros__parameters']['min_throttle_to_move'] == 0.07
    with open(cc.LOC_YAML) as f:
        lo = f.read()
    new = cc.set_yaml_scalar(lo, 'still_gyro_sd', 0.012, section='mpu9250_node')
    assert yaml.safe_load(new)['mpu9250_node']['ros__parameters']['still_gyro_sd'] == 0.012


def test_write_with_backup(tmp_path):
    p = tmp_path / 'x.yaml'
    p.write_text("node:\n  ros__parameters:\n    a: 1.0   # コメント\n")
    cc.update_yaml_keys(str(p), {'a': 2.5}, section='node', write=False)
    assert 'a: 1.0' in p.read_text()                 # --write なしでは書かない
    bak = cc.update_yaml_keys(str(p), {'a': 2.5}, section='node', write=True)
    assert 'a: 2.5   # コメント' in p.read_text()
    assert bak and bak.endswith('.bak') and 'a: 1.0' in open(bak).read()
