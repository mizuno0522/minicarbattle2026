#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""hw_live_check.py の判定の関数を合成データで確かめる (ROS 不要)。

    python3 jetson/ros_ws/tools/test_hw_live_check.py      # または pytest
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hw_live_check as H  # noqa: E402

RNG = np.random.default_rng(0)
G = H.GRAVITY


def lv(results, name=None):
    if isinstance(results, H.Result):
        return results.level
    rs = [r for r in results if name is None or r.name == name]
    assert rs, f'{name} が無い: {results}'
    return H.worst([r.level for r in rs])


# ---------------- 周期 ----------------
def test_rate():
    t = np.arange(0, 10, 0.01)
    assert lv(H.judge_rate('x', t, 100.0)) == H.OK
    assert lv(H.judge_rate('x', t[::3], 100.0)) == H.NG            # 33 Hz
    assert lv(H.judge_rate('x', t[::2], 100.0)) == H.WARN          # 50 Hz
    assert lv(H.judge_rate('x', [], 100.0)) == H.NG
    assert lv(H.judge_rate('x', [], 100.0, required=False)) == H.WARN
    gap = np.concatenate([t[:300], t[500:]])                        # 2 秒の途切れ
    assert lv(H.judge_rate('x', gap, 100.0)) == H.WARN
    assert lv(H.judge_rate('x', t[:200], 100.0, duration_s=10.0)) == H.NG   # 途中で止まった


def test_latency():
    assert lv(H.judge_latency('x', np.full(100, 0.01))) == H.OK
    assert lv(H.judge_latency('x', np.full(100, 0.3))) == H.NG
    assert lv(H.judge_latency('x', np.full(100, -0.2))) == H.NG


def test_frozen():
    s = RNG.normal(size=(200, 6))
    assert lv(H.judge_frozen('x', s)) == H.OK
    s[50:70] = s[50]
    assert lv(H.judge_frozen('x', s)) == H.NG


# ---------------- IMU ----------------
def imu_static(n=1500, norm=G, tilt_deg=0.0, gz_bias=0.0, gsd=0.002, asd=0.03):
    th = math.radians(tilt_deg)
    acc = np.tile([norm * math.sin(th), 0.0, norm * math.cos(th)], (n, 1)) + RNG.normal(0, asd, (n, 3))
    gyr = RNG.normal(0, gsd, (n, 3)) + [0, 0, gz_bias]
    return acc, gyr


def test_accel_norm():
    acc, _ = imu_static()
    assert lv(H.judge_accel_norm(acc, True), '加速度ノルム') == H.OK
    acc, _ = imu_static(norm=0.905 * G)
    assert lv(H.judge_accel_norm(acc, False), '加速度ノルム') == H.WARN     # 未較正 (実機の 0.905 g)
    assert lv(H.judge_accel_norm(acc, True), '加速度ノルム') == H.NG       # 較正したのにずれる
    acc, _ = imu_static(norm=4.9)
    assert lv(H.judge_accel_norm(acc, None), '加速度ノルム') == H.NG
    acc, _ = imu_static(asd=0.3)
    assert lv(H.judge_accel_norm(acc, True), '加速度のばらつき') == H.NG


def test_gravity():
    acc, _ = imu_static()
    assert lv(H.judge_gravity(acc)) == H.OK
    acc, _ = imu_static(tilt_deg=2.5)          # 前後 2.5°: 坂の判定 3.15° の半分を超える
    assert lv(H.judge_gravity(acc), '前後の傾き (坂の判定)') == H.WARN
    acc, _ = imu_static(tilt_deg=4.0)
    assert lv(H.judge_gravity(acc), '前後の傾き (坂の判定)') == H.NG
    acc, _ = imu_static()
    assert lv(H.judge_gravity(-acc)) == H.NG                  # 上下逆
    assert lv(H.judge_gravity(acc[:, [2, 1, 0]])) == H.NG     # x が上 (縦付け)


def test_gyro():
    _, g = imu_static()
    assert lv(H.judge_gyro(g)) == H.OK
    _, g = imu_static(gz_bias=0.044)           # 実機の未補正バイアス級
    assert lv(H.judge_gyro(g), 'ジャイロの静止時の残り') == H.NG
    _, g = imu_static(gz_bias=0.01)
    assert lv(H.judge_gyro(g), 'ジャイロの静止時の残り') == H.WARN
    _, g = imu_static(gsd=0.02)
    assert lv(H.judge_gyro(g), 'ジャイロの雑音') == H.NG


def test_yaw_drift():
    assert lv(H.judge_yaw_drift(0.02, 60.0)) == H.OK
    assert lv(H.judge_yaw_drift(0.1, 60.0)) == H.WARN
    assert lv(H.judge_yaw_drift(0.1, 15.0)) == H.NG     # 0.4 rad/分
    assert lv(H.judge_yaw_drift(0.0, 1.0)) == H.SKIP


def test_motion():
    acc, g = imu_static()
    n = np.linalg.norm(acc, axis=1)
    assert H.motion_check(g, n, np.zeros(50))[0] is False
    g2 = g.copy()
    g2[500:900, 2] += 0.5
    assert H.motion_check(g2, n, np.zeros(50))[0] is True
    assert H.motion_check(g, n, np.full(50, 0.2))[0] is True


def test_temp():
    assert lv(H.judge_temp([35.0] * 10)) == H.OK
    assert lv(H.judge_temp([70.0] * 10)) == H.WARN
    assert lv(H.judge_temp([200.0] * 10)) == H.NG
    assert lv(H.judge_temp([])) == H.SKIP


# ---------------- 地磁気 ----------------
def mag_body(yaw_deg, n=200, h=30.0, down=35.0, noise=0.3, frame='body'):
    """北 (コースの x) に対して yaw 回った車の車体座標の地磁気 [uT]。z 上向きの座標で下向きの鉛直分。"""
    y = math.radians(yaw_deg)
    b = np.array([h * math.cos(-y), h * math.sin(-y), -down])
    m = np.tile(b, (n, 1)) + RNG.normal(0, noise, (n, 3))
    if frame == 'ak8963':         # AK8963 の軸のまま (x↔y、z 反転)
        m = np.column_stack([m[:, 1], m[:, 0], -m[:, 2]])
    return m


UP = np.array([0.0, 0.0, G])


def test_mag_static_ok():
    r = H.judge_mag_static(mag_body(0), UP, calib_default=False, nominal_h=30.0)
    assert lv(r, '地磁気の大きさ') == H.OK                   # 46 uT
    assert lv(r, '水平磁場と融合のゲート') == H.OK
    assert lv(r, '伏角 (重力との角度)') == H.OK
    assert lv(r, '地磁気の静止中の安定性') == H.OK


def test_mag_static_problems():
    # 既定の mag_nominal_ut 46 で日本の水平 30 uT: ゲートの内側だが片寄る
    r = H.judge_mag_static(mag_body(0), UP, calib_default=True, nominal_h=46.0)
    assert lv(r, '水平磁場と融合のゲート') == H.WARN
    assert lv(r, '地磁気の較正') == H.WARN
    # 水平 20 uT は 46±20.7 の外 → 融合が全部捨てる
    r = H.judge_mag_static(mag_body(0, h=20.0), UP, nominal_h=46.0)
    assert lv(r, '水平磁場と融合のゲート') == H.NG
    # AK8963 の軸のまま: 伏角が負に見える
    r = H.judge_mag_static(mag_body(0, frame='ak8963'), UP, nominal_h=30.0)
    assert lv(r, '伏角 (重力との角度)') == H.WARN
    # 揺れる
    r = H.judge_mag_static(mag_body(0, noise=4.0), UP, nominal_h=30.0)
    assert lv(r, '地磁気の静止中の安定性') == H.NG
    # 0 (読めていない)
    r = H.judge_mag_static(np.zeros((50, 3)), UP)
    assert lv(r, '地磁気の大きさ') == H.NG


def test_mag_vs_raw():
    m = mag_body(0)
    assert lv(H.judge_mag_vs_raw(m, m, calib_default=False)) == H.NG
    assert lv(H.judge_mag_vs_raw(m, m + 5.0, calib_default=False)) == H.OK
    assert lv(H.judge_mag_vs_raw(m, [], calib_default=False)) == H.SKIP


def test_mag_heading():
    # 車をコースの x 軸 (0°) に置いた。磁北が x 軸から 20° ずれている = 方位 -20° に見える
    m = mag_body(-20.0)
    assert lv(H.judge_mag_heading(m, 0.0, decl_deg=20.0)) == H.OK
    assert lv(H.judge_mag_heading(m, 0.0, decl_deg=0.0)) == H.WARN
    m = mag_body(-60.0)
    r = H.judge_mag_heading(m, 0.0, decl_deg=0.0)
    assert r.level == H.NG and '+60.0' in r.hint


def test_mag_turn():
    # 正しい軸: 左に 90° 回すと方位も +90°
    assert lv(H.judge_mag_turn(math.radians(90), math.radians(88)), '回転の向き (地磁気 vs ジャイロ)') == H.OK
    # AK8963 の軸のまま: x↔y の入れ替えで方位は逆に回る
    heads0 = H.mag_heading(*mag_body(0, n=1, noise=0, frame='ak8963')[0, :2])
    heads1 = H.mag_heading(*mag_body(90, n=1, noise=0, frame='ak8963')[0, :2])
    d = H.wrap_pi(heads1 - heads0)
    assert d < 0
    assert lv(H.judge_mag_turn(math.radians(90), d), '回転の向き (地磁気 vs ジャイロ)') == H.NG
    # 回し足りない
    assert lv(H.judge_mag_turn(math.radians(10), math.radians(10))) == H.WARN
    # IMU 上下逆 (左に回したのにジャイロ負)
    assert lv(H.judge_mag_turn(math.radians(-90), math.radians(-90)), 'ジャイロ z の符号') == H.NG
    # hard iron で大きさが向きで変わる
    h = 30 + 25 * np.sin(np.linspace(0, 3, 50))
    assert lv(H.judge_mag_turn(math.radians(90), math.radians(90), h), '回したときの水平磁場の変化') == H.NG


def test_mag_motor():
    base = mag_body(0)
    ok = {'base': base, 'thr': mag_body(0)}
    assert lv(H.judge_mag_motor(ok)) == H.OK
    bad = {'base': base, 'thr': mag_body(0) + [6.0, 0, 0]}
    assert lv(H.judge_mag_motor(bad)) == H.NG
    mid = {'base': base, 'thr': mag_body(0) + [0, 3.0, 0]}
    assert lv(H.judge_mag_motor(mid)) == H.WARN


# ---------------- 距離センサ ----------------
def test_range():
    r = 0.6 + RNG.normal(0, 0.005, 300)
    assert lv(H.judge_range('tof_left', r, 0.04, 1.3)) == H.OK
    rg = r.copy()
    rg[::10] = 0.08                                   # 10% の近い誤検出
    res = H.judge_range('tof_left', rg, 0.04, 1.3)
    assert lv(res) == H.NG and '近い誤検出 10.0%' in res[0].msg
    rg = r.copy()
    rg[5] = 0.1                                       # 1 回だけ
    assert lv(H.judge_range('tof_left', rg, 0.04, 1.3)) == H.WARN
    rd = r.copy()
    rd[::3] = np.inf                                  # 33% 途切れ
    assert lv(H.judge_range('tof_left', rd, 0.04, 1.3)) == H.NG
    assert lv(H.judge_range('tof_left', np.full(100, np.inf), 0.04, 1.3)) == H.WARN
    # 何も見えていないのに近い値
    ri = np.full(100, np.inf)
    ri[::20] = 0.2
    assert lv(H.judge_range('sonar_rear', ri, 0.02, 4.0, sonar=True)) == H.NG
    # 本当に近くに物がある (0.25 m) のは誤検出ではない
    rn = 0.25 + RNG.normal(0, 0.003, 200)
    assert lv(H.judge_range('tof_left', rn, 0.04, 1.3)) == H.OK
    assert lv(H.judge_range('tof_left', r, 0.04, 1.3, status_ok=False)) == H.NG
    assert H.judge_range('x', []) == []


# ---------------- LiDAR ----------------
def scan(n=1080, r=2.0, near=None, sd=0.003):
    a0, inc = -math.pi, 2 * math.pi / n
    rr = np.full(n, r) + RNG.normal(0, sd, n)
    if near is not None:
        ang = np.degrees(a0 + inc * np.arange(n))
    rr[np.abs(a0 + inc * np.arange(n)) > math.radians(95.0)] = np.inf      # scan_deskew.py が捨てる
    if near is not None:
        rr[(ang >= near[0]) & (ang <= near[1])] = 0.17
    return (a0, inc, rr.astype(np.float32), 0.15, 12.0)


def test_lidar():
    res = H.judge_lidar([scan() for _ in range(40)])
    assert lv(res) == H.OK
    res = H.judge_lidar([scan(near=(-135, -121)) for _ in range(40)])
    assert lv(res, 'LiDAR の近い点 (写り込み)') == H.WARN
    res = H.judge_lidar([scan(near=(-10, 10)) for _ in range(40)])
    assert lv(res, 'LiDAR の近い点 (写り込み)') == H.NG
    s = scan()
    res = H.judge_lidar([s] * 40)
    assert lv(res, 'LiDAR の更新') == H.NG
    bad = [(a, i, np.where(np.arange(len(r)) % 4 == 0, r, np.inf).astype(np.float32), lo, hi)
           for a, i, r, lo, hi in [scan() for _ in range(20)]]
    assert lv(H.judge_lidar(bad), 'LiDAR の有効点の割合') == H.NG


def test_a1m8_parse():
    # hw_check.py は読み込むと動き出すので、関数だけ取り出す
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'hw_check.py')).read()
    ns = {}
    exec(src[src.index('def parse_a1m8'):src.index('def check_lidar')], ns)

    def node(start, deg, m):
        q, d = int(deg * 64), int(m * 4000)
        return bytes([(15 << 2) | (1 if start else 2), ((q & 0x7f) << 1) | 1, q >> 7, d & 255, d >> 8])
    rev = b''.join(node(k == 0, k, 1.0 + k / 1000) for k in range(360))
    revs = ns['parse_a1m8'](b'\x00\x00' + rev[500:] + rev * 3)       # 途中から始まり、頭に余分なバイト
    assert len(revs) == 2 and len(revs[0]) == 360
    a, r = revs[0][90]                                          # 時計回り 90 度 = ROS の +90 度
    assert abs(a - 90.0) < 0.02 and abs(r - 1.09) < 0.001


def test_tf():
    assert lv(H.judge_tf('base_link', None)) == H.OK
    assert lv(H.judge_tf('laser', None)) == H.NG
    assert lv(H.judge_tf('laser', (0.0, 0.0, 0.1, 0.0), (0.0, 0.0))) == H.WARN
    assert lv(H.judge_tf('laser', (0.12, 0.0, 0.1, 0.0), (0.12, 0.0))) == H.OK
    assert lv(H.judge_tf('laser', (0.12, 0.0, 0.1, 0.0), (0.0, 0.0))) == H.WARN


# ---------------- Arduino ----------------
def status(n=50, **kw):
    base = dict(armed=False, failsafe=False, tof_left_ok=True, tof_right_ok=True, sonar_ok=True, rpm_ok=True,
                tof_fl_ok=True, tof_fr_ok=True, sonar_rear_ok=True, steer_pwm_us=1500, throttle_pwm_us=1500,
                wheel_speed_mps=0.0, frame_errors=3, checksum_errors=0, link_hz=140.0)
    base.update(kw)
    return [dict(base, t=i * 0.2) for i in range(n)]


def test_status():
    assert lv(H.judge_status(status())) == H.OK
    assert lv(H.judge_status(status(rpm_ok=False)), 'rpm_ok') == H.NG
    assert lv(H.judge_status(status(tof_fl_ok=False)), '距離センサの状態ビット') == H.NG
    assert lv(H.judge_status(status(tof_fl_ok=False), ranges_off=('tof',)), '距離センサの状態ビット') == H.OK
    assert lv(H.judge_status(status(sonar_ok=False)), '距離センサの状態ビット') == H.WARN
    assert lv(H.judge_status(status(link_hz=20.0)), 'Arduino のリンクレート link_hz') == H.NG
    assert lv(H.judge_status(status(wheel_speed_mps=0.3)), '車輪速 (静止)') == H.NG
    st = status()
    for i, s in enumerate(st):
        s['checksum_errors'] = i * 3
    assert lv(H.judge_status(st), 'シリアルの受信エラー') == H.NG


def test_camera():
    st = [(120.0, 50.0, i, 640, 360, 'bgr8') for i in range(30)]
    assert lv(H.judge_camera(st)) == H.OK
    st = [(0.0, 0.0, i, 640, 360, 'bgr8') for i in range(30)]
    assert lv(H.judge_camera(st)) == H.NG
    st = [(120.0, 50.0, 7, 640, 360, 'bgr8') for i in range(30)]
    assert lv(H.judge_camera(st), 'カメラの更新') == H.NG


def test_fusion():
    s = dict(ok_wheel=True, ok_imu=True, ok_mag=False, ok_tof=True, ok_sonar=True, ok_lidar=True, ok_camera=False,
             data_health=0.95, worst_age_s=0.03, range_sources=5, n_dropped=0)
    res = H.judge_fusion([s] * 20, use_mag=True, lidar_present=True, mag_present=True)
    assert lv(res, 'ok_mag') == H.WARN
    assert lv(res, '融合の data_health') == H.OK
    res = H.judge_fusion([dict(s, ok_imu=False, data_health=0.3)] * 20)
    assert lv(res, 'ok_imu') == H.NG
    assert lv(res, '融合の data_health') == H.NG


def test_mag_heading_matches_fusion():
    # fusion_ekf.mag_heading と同じ式か (src から読み込んで比べる)
    sys.path.insert(0, os.path.join(H._SRC, 'minicar_fusion', 'scripts'))
    try:
        import fusion_ekf
    except Exception:   # noqa: BLE001
        return
    for bx, by in [(30, 0), (0, 30), (-20, 5), (3, -40)]:
        assert abs(fusion_ekf.mag_heading(bx, by) - H.mag_heading(bx, by)) < 1e-12


if __name__ == '__main__':
    n = 0
    for k, f in sorted(globals().items()):
        if k.startswith('test_') and callable(f):
            f()
            n += 1
    print(f'OK: {n} 件')
