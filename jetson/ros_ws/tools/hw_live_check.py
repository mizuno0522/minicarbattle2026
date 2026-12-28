#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
起動後のハードウェア点検 (中身の点検)。

check_hw.sh が「起動前に繋がっているか」を見るのに対し、これはドライバ・センサの
ノードが立ち上がった後に**トピックを数秒〜数十秒購読して、値が正しいか**を見る。
項目ごとに OK / 注意 / ★NG と、測った値・理由・直し方の手がかりを出し、
★NG が 1 つでもあれば終了コード 1。

前提: **車は床に置いて静止させる** (静止を前提にした点検は、車輪速・IMU で動いていたら
警告して測り直しを促す)。起動直後は mpu9250_node がジャイロバイアスを取るので、
「ジャイロバイアス確定」のログが出てから実行する。

使い方 (ROS の環境を source してから。jetson/scripts/check_live.sh が薄いラッパ):
    ros2 launch minicar_bringup calibration.launch.py      # 別端末 (アクチュエータを試すならこちら)
    python3 hw_live_check.py                     # 静止点検 15 秒
    python3 hw_live_check.py --duration 60       # ヨーのドリフトを 1 分で見る (較正手順 3.)
    python3 hw_live_check.py --heading-deg 0     # 車をコースの x 軸の向きに置いて地磁気の方位を合わせる
    python3 hw_live_check.py --mag-turn          # 手で車を左に 90〜180° 回して地磁気とジャイロの向きを比べる
    python3 hw_live_check.py --motor-test        # ★車輪を浮かせて★ モーター電流で地磁気が乱れないか
    python3 hw_live_check.py --actuators         # ★車輪を浮かせて★ ステア左右・スロットルを人の目で確認
    python3 hw_live_check.py --no-lidar --no-camera   # 積んでいない構成

--motor-test / --actuators は /actuator_cmd を直接出す。cmd_arbiter (race.launch) が
動いていると取り合うので拒否する (calibration.launch.py で起動すること)。
終わり・Ctrl-C・例外では必ずニュートラル + ディスアームを送る (arduino_bridge も
cmd_timeout_s 0.25 秒で中立に落ちる)。

判定の関数 (judge_*) は ROS なしで呼べる。単体テストは test_hw_live_check.py。
"""

import argparse
import math
import os
import signal
import sys
import threading
import time
from collections import defaultdict

import numpy as np

try:
    import yaml
except ImportError:          # pragma: no cover
    yaml = None

OK, WARN, NG, SKIP = 'OK', '注意', '★NG', '－'
_RANK = {SKIP: 0, OK: 1, WARN: 2, NG: 3}
GRAVITY = 9.80665

# ---- 期待値 (根拠はコード・設定。ノードのパラメータが引ければそちらを使う) ----
# arduino/minicar_fw_2026.ino: TOF_PERIOD_MS 10 x 4 本 → 各 25 Hz、SONAR_PERIOD_MS 40 で前後交互 → 各 12.5 Hz、
# RPM_PERIOD_MS 50 → 20 Hz。arduino_bridge は /vehicle_status を 0.2 秒ごと (5 Hz)
FW_TOF_HZ = 25.0
FW_SONAR_HZ = 12.5
FW_RPM_HZ = 20.0
BRIDGE_STATUS_HZ = 5.0
LIDAR_HZ = 7.2                # RPLIDAR A1M8。12/27 実測
RANGE_NAMES = ('tof_left', 'tof_right', 'tof_fl', 'tof_fr', 'sonar_front', 'sonar_rear')
# 日本の地磁気 (国土地理院 2020 年値の目安): 全磁力 44〜51 uT、水平分力 27〜33 uT、伏角 45〜55°
JP_TOTAL_UT = (44.0, 51.0)
JP_HORIZ_UT = 30.0
JP_DIP_DEG = 49.0


class Result:
    __slots__ = ('section', 'name', 'level', 'msg', 'hint')

    def __init__(self, name, level, msg, hint='', section=''):
        self.section = section
        self.name = name
        self.level = level
        self.msg = msg
        self.hint = hint

    def __repr__(self):
        return f'Result({self.name!r}, {self.level!r}, {self.msg!r})'


def worst(levels):
    lv = [x for x in levels]
    return max(lv, key=lambda x: _RANK[x]) if lv else SKIP


def grade(value, ok_max, warn_max):
    """value が ok_max 以下なら OK、warn_max 以下なら注意、それ以上は NG。"""
    if value <= ok_max:
        return OK
    if value <= warn_max:
        return WARN
    return NG


def circ_mean(a):
    a = np.asarray(a, dtype=float)
    return float(math.atan2(np.mean(np.sin(a)), np.mean(np.cos(a))))


def circ_std(a):
    a = np.asarray(a, dtype=float)
    r = math.hypot(np.mean(np.sin(a)), np.mean(np.cos(a)))
    return float(math.sqrt(max(0.0, -2.0 * math.log(max(r, 1e-12)))))


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


def mag_heading(bx, by):
    """minicar_fusion/fusion_ekf.py の mag_heading と同じ式 (x 前 / y 左の車体座標)。"""
    return wrap_pi(-math.atan2(by, bx))


# =====================================================================
# 判定の関数 (ROS なしで呼べる)
# =====================================================================
def judge_rate(name, recv_times, expected_hz, required=True, ok_ratio=0.8, warn_ratio=0.5,
               duration_s=None, absent_hint=''):
    """周期と途切れ。recv_times は受信時刻 [s] の列。"""
    n = len(recv_times)
    if n == 0:
        lvl = NG if required else WARN
        return Result(name, lvl, '来ていない', absent_hint)
    if n < 3:
        return Result(name, NG if required else WARN, f'{n} 通しか来ない (止まっている?)', absent_hint)
    t = np.asarray(recv_times, dtype=float)
    span = t[-1] - t[0]
    hz = (n - 1) / span if span > 0 else float('inf')
    gaps = np.diff(t)
    max_gap = float(np.max(gaps))
    msg = f'{hz:.1f} Hz'
    if expected_hz:
        msg += f' (期待 {expected_hz:.1f})'
    msg += f'、最大の間隔 {max_gap * 1000:.0f} ms'
    if duration_s and t[-1] - t[0] < 0.5 * duration_s:
        # 途中で止まった
        return Result(name, NG, msg + f'、測定の途中で止まった ({span:.1f}/{duration_s:.0f} 秒しか来ていない)',
                      'ノードが落ちていないか、ログを見る')
    if not expected_hz:
        return Result(name, OK, msg)
    ratio = hz / expected_hz
    lvl = OK if ratio >= ok_ratio else (WARN if ratio >= warn_ratio else NG)
    hint = ''
    if lvl != OK:
        hint = '周期が足りない。CPU 負荷 (top)・ケーブル・ドライバのログを見る'
    gap_lim = max(0.5, 5.0 / expected_hz)
    if lvl == OK and max_gap > gap_lim:
        lvl = WARN
        hint = f'{max_gap:.2f} 秒の途切れがあった (目安 {gap_lim:.2f} 秒以内)。接触不良・負荷の山を疑う'
    return Result(name, lvl, msg, hint)


def judge_latency(name, delays):
    """header.stamp から受信までの遅れ [s]。"""
    if len(delays) == 0:
        return Result(name, SKIP, '時刻付きのメッセージなし')
    d = np.asarray(delays, dtype=float)
    med = float(np.median(d))
    p95 = float(np.percentile(d, 95))
    msg = f'中央値 {med * 1000:.0f} ms、95% {p95 * 1000:.0f} ms'
    if med < -0.05:
        return Result(name, NG, msg + ' (時刻が未来)',
                      '送り側と時計がずれている (別 PC・use_sim_time の食い違い)。sensor_fusion は古さで捨てる')
    lvl = grade(med, 0.05, 0.2)
    if lvl == OK and p95 > 0.2:
        lvl = WARN
    hint = '' if lvl == OK else 'sensor_fusion は data_timeout_s (0.5 秒) を超えた測距を捨てる。CPU 負荷を見る'
    return Result(name, lvl, msg, hint)


def judge_frozen(name, samples, run_ok=3, run_ng=10):
    """同じ値が続くか (I2C が固まると最後の値を返し続ける)。samples は (N, k)。"""
    s = np.asarray(samples, dtype=float)
    if len(s) < 5:
        return Result(name, SKIP, 'サンプル不足')
    same = np.all(s[1:] == s[:-1], axis=1)
    run = best = 0
    for x in same:
        run = run + 1 if x else 0
        best = max(best, run)
    best += 1 if best else 0
    msg = f'同じ値の連続 最大 {best} 回' if best else '同じ値の連続なし'
    if best >= run_ng:
        return Result(name, NG, msg, 'データが凍結している。I2C の配線・電源、ノードの再起動')
    if best >= run_ok:
        return Result(name, WARN, msg, '値が更新されていない時間がある')
    return Result(name, OK, msg)


def motion_check(gyro, accel_norm, wheel_speeds, win=25, gyro_sd_th=0.02, gyro_mean_th=0.05,
                 accel_sd_th=0.5, wheel_th=0.03):
    """静止していたか。(moved: bool, 説明)。窓ごとのばらつきと車輪速で見る。"""
    reasons = []
    g = np.asarray(gyro, dtype=float).reshape(-1, 3) if len(gyro) else np.zeros((0, 3))
    a = np.asarray(accel_norm, dtype=float)
    nwin = len(g) // win
    bad = 0
    for i in range(nwin):
        gw = g[i * win:(i + 1) * win]
        aw = a[i * win:(i + 1) * win] if len(a) >= (i + 1) * win else np.zeros(1)
        if (np.max(np.std(gw, axis=0)) > gyro_sd_th or np.max(np.abs(np.mean(gw, axis=0))) > gyro_mean_th
                or np.std(aw) > accel_sd_th):
            bad += 1
    if nwin and bad / nwin > 0.1:
        reasons.append(f'IMU が {bad}/{nwin} 区間で動いていた')
    w = np.abs(np.asarray(wheel_speeds, dtype=float))
    if len(w) and np.mean(w > wheel_th) > 0.05:
        reasons.append(f'車輪速が出ていた (最大 {np.max(w):.2f} m/s)')
    return bool(reasons), '、'.join(reasons)


def judge_accel_norm(accel, calibrated):
    """静止時の加速度ノルム。calibrated: accel_calib.yaml が既定値でないか (None は不明)。"""
    a = np.asarray(accel, dtype=float).reshape(-1, 3)
    n = np.linalg.norm(a, axis=1)
    mean = float(np.mean(n))
    sd = float(np.std(n))
    err = mean - GRAVITY
    msg = f'{mean:.3f} m/s² (期待 {GRAVITY:.2f}、ずれ {err:+.3f}、ばらつき {sd:.3f})'
    out = []
    if abs(err) > 2.0:
        out.append(Result('加速度ノルム', NG, msg, 'レンジ設定・素子の故障を疑う (accel_range_g、WHO_AM_I)'))
    elif calibrated is False:
        lvl = WARN
        out.append(Result('加速度ノルム', lvl, msg + '、accel_calib.yaml が既定値 (未較正)',
                          '6 面較正: python3 src/minicar_localization/scripts/accel_calib.py → colcon build '
                          '(実機は未較正で 0.905 g = -0.93 m/s² 出ていた。静止判定はばらつきで動くが、'
                          '加速度の絶対値を使う判定が効かない)'))
    else:
        lvl = grade(abs(err), 0.15, 0.5)
        hint = '' if lvl == OK else ('較正が効いていない。accel_calib.py をやり直すか、install に反映されているか '
                                    '(colcon build) を確かめる。ノルムが 0.35 以上ずれると mpu9250_node の静止判定が成立しない')
        out.append(Result('加速度ノルム', lvl, msg, hint))
    lvl = grade(sd, 0.05, 0.15)
    out.append(Result('加速度のばらつき', lvl, f'{sd:.3f} m/s² (静止時の実測 0.03、静止判定の閾値 still_accel_sd 0.15)',
                      '' if lvl == OK else '振動源 (ファン・手で触れている) か素子の不良。0.15 を超えると静止判定が成立しない'))
    return out


def judge_gravity(accel, slope_pitch_th=0.055):
    """重力の向き。車体が水平なら +z が支配的 (imu_filter_node は gz をそのままヨーレートに使う)。"""
    a = np.asarray(accel, dtype=float).reshape(-1, 3)
    m = np.mean(a, axis=0)
    norm = float(np.linalg.norm(m))
    if norm < 1.0:
        return [Result('重力の向き', NG, f'加速度がほぼ 0 ({norm:.2f} m/s²)', '加速度が読めていない')]
    u = m / norm
    ax_i = int(np.argmax(np.abs(u)))
    names = 'xyz'
    sign = '+' if u[ax_i] > 0 else '-'
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, u[2]))))
    pitch = math.asin(max(-1.0, min(1.0, u[0])))      # 前後の傾き (Madgwick の pitch の大きさと同じ)
    roll = math.atan2(u[1], u[2])
    msg = (f'単位ベクトル ({u[0]:+.3f}, {u[1]:+.3f}, {u[2]:+.3f})、支配軸 {sign}{names[ax_i]}、'
           f'z からの傾き {tilt:.1f}° (前後 {math.degrees(pitch):+.1f}°、左右 {math.degrees(roll):+.1f}°)')
    out = []
    if not (ax_i == 2 and u[2] > 0):
        out.append(Result('重力の向き', NG, msg,
                          f'IMU の取付の向きが違う ({sign}{names[ax_i]} が上)。imu_filter_node は z を鉛直上向き・x を前とみなし '
                          'ジャイロ z をそのままヨーレートに使う。基板の z を上・x を前に付け直す'))
        return out
    lvl = grade(tilt, 5.0, 15.0)
    out.append(Result('重力の向き', lvl, msg,
                      '' if lvl == OK else '床が水平か確かめる。水平なのに傾くなら IMU の取付が傾いている'))
    p_lvl = OK if abs(pitch) <= 0.5 * slope_pitch_th else (WARN if abs(pitch) <= slope_pitch_th else NG)
    out.append(Result('前後の傾き (坂の判定)', p_lvl,
                      f'{abs(pitch):.3f} rad (坂の判定 slope_pitch_th {slope_pitch_th:.3f} rad)',
                      '' if p_lvl == OK else
                      '/imu/pitch は絶対値で坂②の判定に使われる。床が水平でこれなら、平らな所で坂と誤判定する。'
                      'IMU を水平に付け直す'))
    return out


def judge_gyro(gyro, bias_ready=None, still_gyro_sd=0.010):
    """/imu/data_raw のジャイロ (バイアス補正後) の静止時の残りと雑音。"""
    g = np.asarray(gyro, dtype=float).reshape(-1, 3)
    mean = np.mean(g, axis=0)
    sd = np.std(g, axis=0)
    out = []
    bz = abs(float(mean[2]))
    bxy = float(np.max(np.abs(mean[:2])))
    msg = (f'平均 ({mean[0]:+.4f}, {mean[1]:+.4f}, {mean[2]:+.4f}) rad/s '
           f'(z {math.degrees(mean[2]):+.2f}°/s)')
    lvl = grade(bz, 0.005, 0.02)
    hint = ''
    if lvl != OK:
        hint = ('静止で z が 0 に戻らない = バイアスが取れていない。mpu9250_node の「ジャイロバイアス確定」を待つか '
                'ros2 topic pub -1 /imu/recalibrate std_msgs/Bool "data: true" (静止させて)')
        if bias_ready is False:
            hint = 'バイアス推定がまだ終わっていない (ログに「確定」が無い)。' + hint
    if lvl == OK and bxy > 0.02:
        lvl = WARN
        hint = 'x/y のバイアスが残っている (ヨーには効かないが姿勢に効く)'
    out.append(Result('ジャイロの静止時の残り', lvl, msg, hint))
    sdm = float(np.max(sd))
    lvl = grade(sdm, 0.005, still_gyro_sd)
    out.append(Result('ジャイロの雑音', lvl,
                      f'標準偏差 最大 {sdm:.4f} rad/s (実測 0.0014〜0.0038、静止判定の閾値 still_gyro_sd {still_gyro_sd})',
                      '' if lvl == OK else '振動しているか素子不良。still_gyro_sd を超えるとバイアス推定が永久に終わらない'))
    return out


def judge_yaw_drift(drift_rad, duration_s, source=''):
    """静止中のヨーの変化。較正手順 3.: 1 分で 0.05 rad 以内なら良好。"""
    if duration_s < 3.0:
        return Result('ヨーのドリフト', SKIP, '測定が短すぎる')
    per_min = abs(drift_rad) * 60.0 / duration_s
    lvl = grade(per_min, 0.05, 0.15)
    msg = (f'{math.degrees(drift_rad):+.2f}° / {duration_s:.0f} 秒 = {per_min:.3f} rad/分 {source}'
           f'(目安 0.05 rad/分 以内)')
    hint = ''
    if lvl != OK:
        hint = ('バイアスの取り直し: 静止させて /imu/recalibrate。直らなければ温度が落ち着くまで (電源投入後数分) 待つ')
    if duration_s < 30.0:
        msg += ' ※短い測定からの換算。--duration 60 で確かめる'
    return Result('ヨーのドリフト', lvl, msg, hint)


def judge_temp(temps):
    if len(temps) == 0:
        return Result('IMU 温度', SKIP, '/imu/temp が来ていない (sim には無い)')
    t = np.asarray(temps, dtype=float)
    m = float(np.mean(t))
    msg = f'{m:.1f} °C (変化 {np.max(t) - np.min(t):.1f} °C)'
    if m < -10 or m > 85:
        return Result('IMU 温度', NG, msg, '読み出しがおかしい (素子の規格 -40〜85 °C)')
    if m > 60:
        return Result('IMU 温度', WARN, msg, '熱い。Jetson・ESC の近くなら離す (ジャイロのバイアスが温度で動く)')
    return Result('IMU 温度', OK, msg)


def is_default_mag_calib(offset, softiron):
    return bool(np.allclose(offset, 0.0) and np.allclose(softiron, np.eye(3)))


def judge_mag_static(mag_ut, accel_mean=None, calib_default=None, nominal_h=46.0, tol=0.45):
    """静止時の地磁気。mag_ut は (N,3) [uT]。"""
    m = np.asarray(mag_ut, dtype=float).reshape(-1, 3)
    out = []
    mean = np.mean(m, axis=0)
    total = np.linalg.norm(m, axis=1)
    horiz = np.hypot(m[:, 0], m[:, 1])
    tm = float(np.mean(total))
    hm = float(np.mean(horiz))
    msg = f'全磁力 {tm:.1f} uT、水平 (x,y) {hm:.1f} uT、平均 ({mean[0]:+.1f}, {mean[1]:+.1f}, {mean[2]:+.1f})'
    if tm < 5.0:
        out.append(Result('地磁気の大きさ', NG, msg, 'ほぼ 0。AK8963 が読めていない (ログの「AK8963 初期化失敗」)'))
        return out
    if tm > 200.0:
        out.append(Result('地磁気の大きさ', NG, msg, '大きすぎる。磁石 (モーター・スピーカー) の近くか飽和'))
        return out
    lo, hi = JP_TOTAL_UT
    if lo - 6 <= tm <= hi + 7:
        lvl = OK
    elif 25.0 <= tm <= 80.0:
        lvl = WARN
    else:
        lvl = NG
    hint = ''
    if lvl != OK:
        hint = (f'日本の全磁力はおよそ {lo:.0f}〜{hi:.0f} uT。外れるのは未較正 (車体の鉄・モーターの磁石の hard iron) か '
                '近くの鉄骨。較正済みでこれなら較正をやり直す')
        if calib_default:
            hint = '未較正なので外れていてもおかしくない。' + hint
    out.append(Result('地磁気の大きさ', lvl, msg, hint))
    # fusion のゲート: |水平 - mag_nominal_ut| <= tol * nominal
    gate = tol * nominal_h
    dev = hm - nominal_h
    if abs(dev) > gate:
        g_lvl = NG
        g_hint = (f'sensor_fusion は水平磁場が {nominal_h:.0f}±{gate:.1f} uT の外だと地磁気を全部捨てる (ok_mag=false)。'
                  f'fusion.yaml の mag_nominal_ut を実測 {hm:.0f} に合わせる (会場で走らせながら測るのが本筋)')
    elif abs(dev) > 0.25 * nominal_h:
        g_lvl = WARN
        g_hint = (f'ゲートの内側だが片寄っている。mag_nominal_ut ({nominal_h:.0f}) を実測 {hm:.0f} に近づける'
                  f' (日本の水平分力はおよそ {JP_HORIZ_UT:.0f} uT)')
    else:
        g_lvl, g_hint = OK, ''
    out.append(Result('水平磁場と融合のゲート', g_lvl,
                      f'水平 {hm:.1f} uT、mag_nominal_ut {nominal_h:.1f}±{gate:.1f} (ずれ {dev:+.1f})', g_hint))
    # 伏角 (重力と比べる)。軸の取り違えの手がかり
    if accel_mean is not None and np.linalg.norm(accel_mean) > 1.0:
        up = np.asarray(accel_mean, dtype=float) / np.linalg.norm(accel_mean)
        dip = math.degrees(math.asin(max(-1.0, min(1.0, -float(np.dot(mean, up)) / max(1e-9, np.linalg.norm(mean))))))
        msg = f'{dip:+.1f}° (日本はおよそ +{JP_DIP_DEG:.0f}°、下向きが正)'
        if dip < -20.0:
            out.append(Result('伏角 (重力との角度)', WARN, msg,
                              '地磁気の z が加速度の z と逆向きに見える。AK8963 の軸 (x↔y 入れ替え・z 反転) を加速度の軸に'
                              '合わせずに配信している疑い (mpu9250_node の mag_axis_remap を確かめる)。--mag-turn で回転の向きを確かめる'))
        elif 30.0 <= dip <= 65.0:
            out.append(Result('伏角 (重力との角度)', OK, msg))
        else:
            out.append(Result('伏角 (重力との角度)', WARN, msg,
                              '未較正の hard iron か軸の取り違えで日本の値から外れている。--mag-turn で確かめる'))
    # 静止中の安定性
    heads = np.array([mag_heading(x, y) for x, y in m[:, :2]])
    hsd = math.degrees(circ_std(heads))
    tsd = float(np.std(total))
    lvl = worst([grade(hsd, 2.0, 6.0), grade(tsd, 1.5, 4.0)])
    out.append(Result('地磁気の静止中の安定性', lvl, f'方位のばらつき {hsd:.2f}°、大きさのばらつき {tsd:.2f} uT',
                      '' if lvl == OK else '静止しているのに揺れる。近くで電流が流れている (ESC・Jetson の電源線) '
                      'か配線の雑音。融合は 1σ 17° を見込んでいる'))
    if calib_default is True:
        out.append(Result('地磁気の較正', WARN, 'mag_calib.yaml が既定値 (オフセット 0・単位行列) = 未較正',
                          '8 の字に回して /imu/mag_raw を記録し楕円体で hard/soft iron を求める。'
                          'sensor_fusion は auto_hard_iron で水平の hard iron を走りながら推定するが、'
                          '一周分の向き (8 方位中 6) が揃うまで地磁気を使わない'))
    elif calib_default is False:
        out.append(Result('地磁気の較正', OK, 'mag_calib.yaml に較正値が入っている'))
    return out


def judge_mag_vs_raw(mag_ut, raw_ut, calib_default):
    """較正が /imu/mag に効いているか (較正済みなのに raw と同じなら読めていない)。"""
    if len(mag_ut) == 0 or len(raw_ut) == 0:
        return Result('較正の適用', SKIP, '/imu/mag_raw が無い (sim には無い)')
    d = float(np.linalg.norm(np.mean(np.asarray(mag_ut), axis=0) - np.mean(np.asarray(raw_ut), axis=0)))
    if calib_default is False and d < 0.05:
        return Result('較正の適用', NG, f'/imu/mag と /imu/mag_raw の差 {d:.2f} uT (同じ)',
                      'mag_calib.yaml の較正値が読まれていない。colcon build でインストールに反映し、ノードを起動し直す')
    if calib_default is True and d > 0.05:
        return Result('較正の適用', WARN, f'既定値なのに /imu/mag と raw が {d:.2f} uT 違う',
                      'インストール側の mag_calib.yaml が src と違う。colcon build し直す')
    return Result('較正の適用', OK, f'/imu/mag と raw の差 {d:.2f} uT')


def judge_mag_heading(mag_ut, heading_deg, decl_deg=0.0, max_inno_deg=35.0):
    """既知の向き (コースの x 軸からの角度、左回り正) に置いたときの地磁気の方位。"""
    m = np.asarray(mag_ut, dtype=float).reshape(-1, 3)
    heads = [mag_heading(x, y) for x, y in m[:, :2]]
    h = circ_mean(heads)
    fused = wrap_pi(h + math.radians(decl_deg))
    err = math.degrees(wrap_pi(fused - math.radians(heading_deg)))
    need = math.degrees(wrap_pi(math.radians(heading_deg) - h))
    msg = (f'地磁気の方位 {math.degrees(h):+.1f}°、mag_declination_deg {decl_deg:+.1f} を足して {math.degrees(fused):+.1f}°、'
           f'置いた向き {heading_deg:+.1f}° とのずれ {err:+.1f}°')
    lvl = grade(abs(err), 10.0, max_inno_deg)
    hint = f'fusion.yaml の mag_declination_deg を {need:+.1f} にする (未較正・auto_hard_iron 前の値なので、' \
           f'較正後か会場の 2〜3 か所・数方向で測って平均する)'
    if lvl == NG:
        hint = f'残差ゲート mag_max_innovation_deg ({max_inno_deg:.0f}°) を超えるので、地磁気は捨てられるか、' \
               f'ヨーを誤った向きへ引っ張る。' + hint
    return Result('方位と地図の向き', lvl, msg, hint if lvl != OK else f'(推奨 mag_declination_deg {need:+.1f})')


def judge_mag_turn(d_gyro_rad, d_mag_rad, horiz_ut=None, user_ccw=True):
    """手で車を回したときの、ジャイロ積分と地磁気の方位の変化の比べ。"""
    out = []
    dg = math.degrees(d_gyro_rad)
    dm = math.degrees(d_mag_rad)
    msg = f'ジャイロ積分 {dg:+.1f}°、地磁気の方位 {dm:+.1f}°'
    if abs(dg) < 30.0:
        out.append(Result('回転の向き (地磁気 vs ジャイロ)', WARN, msg + ' (回し足りない)',
                          '床に置いたまま 90〜180° 回して測り直す'))
        return out
    if user_ccw and dg < 0:
        out.append(Result('ジャイロ z の符号', NG, f'左回りに回したのにジャイロ積分が {dg:+.1f}°',
                          'ROS の約束 (REP-103) は左回りが正。IMU が上下逆に付いている。付け直す'))
    elif user_ccw:
        out.append(Result('ジャイロ z の符号', OK, f'左回りでジャイロ積分 {dg:+.1f}°'))
    ratio = dm / dg
    if ratio < 0:
        out.append(Result('回転の向き (地磁気 vs ジャイロ)', NG, msg + f' (比 {ratio:+.2f}、逆向き)',
                          '地磁気の方位がジャイロと逆に回る = 地磁気の軸が加速度/ジャイロの軸と合っていない。'
                          'MPU-9250 の AK8963 は x と y が入れ替わり z が逆向き (データシート)。mpu9250_node の mag_axis_remap '
                          '(既定 ak8963 = (y,x,-z) にそろえる) を確かめ、ak8963 なのに逆なら none に、none なら ak8963 にする。'
                          '直るまで fusion.yaml の use_magnetometer: false'))
    else:
        lvl = OK if 0.75 <= ratio <= 1.3 else (WARN if 0.4 <= ratio <= 2.0 else NG)
        out.append(Result('回転の向き (地磁気 vs ジャイロ)', lvl, msg + f' (比 {ratio:.2f})',
                          '' if lvl == OK else
                          '向きは合っているが量が合わない = hard/soft iron の歪み (未較正) か近くの鉄。較正するか '
                          '鉄から離れて測り直す'))
    if horiz_ut is not None and len(horiz_ut) > 5:
        h = np.asarray(horiz_ut, dtype=float)
        var = float((np.max(h) - np.min(h)) / max(1e-6, np.mean(h)))
        lvl = grade(var, 0.15, 0.4)
        out.append(Result('回したときの水平磁場の変化', lvl,
                          f'{np.min(h):.1f}〜{np.max(h):.1f} uT (変化 {var * 100:.0f}%)',
                          '' if lvl == OK else
                          '向きで大きさが変わる = hard iron (車体の磁石・鉄) が大きい。較正するか IMU をモーターから離す。'
                          '40% を超えると融合の大きさのゲート (±45%) で一部の向きが捨てられる'))
    return out


def judge_mag_motor(phases):
    """モーター・ステアを動かしたときの地磁気の変化。phases は {名前: (N,3) uT} で 'base' が基準。"""
    out = []
    base = np.asarray(phases.get('base', []), dtype=float).reshape(-1, 3)
    if len(base) < 5:
        return [Result('モーターと地磁気', SKIP, '基準のデータが足りない')]
    b0 = np.mean(base, axis=0)
    h0 = mag_heading(b0[0], b0[1])
    for name, data in phases.items():
        if name == 'base':
            continue
        d = np.asarray(data, dtype=float).reshape(-1, 3)
        if len(d) < 5:
            out.append(Result(f'地磁気 ({name})', SKIP, 'データが足りない'))
            continue
        b = np.mean(d, axis=0)
        dv = float(np.linalg.norm(b - b0))
        dh = abs(math.degrees(wrap_pi(mag_heading(b[0], b[1]) - h0)))
        lvl = worst([grade(dv, 2.0, 5.0), grade(dh, 3.0, 10.0)])
        hint = ''
        if lvl != OK:
            if name.startswith('戻し'):
                hint = '止めた後も戻らない = 磁化・温度で変わった、または車体が動いた'
            else:
                hint = ('電流の磁場で地磁気が乱れる。IMU を ESC・モーター・電源線から離す (線はより合わせる)。'
                        '空転の電流は実走の数分の一なので、実走ではもっと乱れる。'
                        '残差ゲート 35° を超えれば融合が捨てるが、それ以下の乱れはヨーに入る')
        out.append(Result(f'地磁気 ({name})', lvl, f'ベクトルの変化 {dv:.2f} uT、方位の変化 {dh:.1f}°', hint))
    return out


def judge_range(name, ranges, min_r=None, max_r=None, sonar=False, status_ok=None):
    """ToF/超音波 (sensor_msgs/Range、無効は +inf) の静止中の値。"""
    out = []
    r = np.asarray(ranges, dtype=float)
    n = len(r)
    if n == 0:
        return out
    fin = np.isfinite(r)
    nf = int(fin.sum())
    inf_frac = 1.0 - nf / n
    if status_ok is False:
        out.append(Result(f'{name} の状態ビット', NG if not sonar else WARN, 'false',
                          'ToF は Arduino 起動時の初期化に失敗 (XSHUT・I2C・電源)。Arduino をリセットして直らなければ配線'
                          if not sonar else '直近の計測が無効 (前 4 m 以内に何も無いか、エコーが返らない)'))
    if nf == 0:
        out.append(Result(f'{name} の値', WARN, f'{n} 回すべて無効 (inf)',
                          '範囲内 (ToF 横 1.3 m・斜め 2 m・超音波 4 m) に物が無いか、センサ不良。'
                          '20〜50 cm に箱か手を置いて測り直す'))
        return out
    v = r[fin]
    med = float(np.median(v))
    if nf / n >= 0.5:
        ghost = fin & (r >= 0.03) & (r <= 0.40) & (r < med - max(0.10, 0.25 * med))
    else:
        # ほとんど何も見えていないのに近い値が出る = 誤検出
        ghost = fin & (r >= 0.03) & (r <= 0.40)
    g_frac = float(ghost.sum()) / n
    good = v[(v >= med - max(0.10, 0.25 * med))] if nf / n >= 0.5 else v[~((v >= 0.03) & (v <= 0.40))]
    sd = float(1.4826 * np.median(np.abs(good - np.median(good)))) if len(good) >= 3 else 0.0
    far = fin & (r > med + max(0.15, 0.25 * med))
    f_frac = float(far.sum()) / n if nf / n >= 0.5 else 0.0
    msg = (f'中央値 {med:.3f} m、ばらつき {sd * 1000:.0f} mm、無効 {inf_frac * 100:.0f}%、'
           f'近い誤検出 {g_frac * 100:.1f}%、遠くへの飛び {f_frac * 100:.1f}% ({n} 回)')
    lv = []
    hints = []
    if g_frac >= 0.05:
        lv.append(NG)
    elif g_frac > 0:
        lv.append(WARN)
    if g_frac > 0:
        hints.append('0.03〜0.4 m の飛びは融合で至近の壁に見え、急減速・後退の原因になる。'
                     '配線・電源の雑音、他の超音波の混信、カバーの反射を疑う。直らなければ hw_params.yaml の ranges_off で外す')
    if nf / n >= 0.5:
        lv.append(grade(inf_frac, 0.10, 0.30))
        if inf_frac > 0.10:
            hints.append('値が途切れる (見えている物が時々無効になる)。物が範囲の端に近いか、反射の弱い面')
        lv.append(grade(f_frac, 0.02, 0.10))
        if f_frac > 0.02:
            hints.append('遠くへ飛ぶ値が混ざる')
        sd_ok, sd_warn = (0.02, 0.05) if sonar else (0.015, 0.04)
        lv.append(grade(sd, sd_ok, sd_warn))
        if sd > sd_ok:
            hints.append('静止中のばらつきが大きい')
    else:
        lv.append(WARN)
        hints.append(f'無効が {inf_frac * 100:.0f}% (ほとんど何も見えていない)。物を置いて測り直す')
    if min_r is not None and max_r is not None:
        bad = fin & ((r < min_r - 1e-6) | (r > max_r + 1e-6))
        if bad.any():
            lv.append(WARN)
            hints.append(f'測距範囲 {min_r}〜{max_r} m の外の値 {int(bad.sum())} 回')
    out.append(Result(f'{name} の値', worst(lv), msg, '。'.join(hints)))
    return out


def judge_lidar(scans, edge_deg=100.0, near_m=0.20, fov_deg=95.0):
    """scans: [(angle_min, angle_inc, ranges(np), range_min, range_max)]。"""
    out = []
    if not scans:
        return out
    a0, inc, r_last, rmin, rmax = scans[-1]
    npts = len(r_last)
    span = math.degrees(inc * (npts - 1))
    out.append(Result('LiDAR の点数・範囲', OK if npts >= 500 else NG,
                      f'{npts} 点、{math.degrees(a0):+.1f}°〜{math.degrees(a0 + inc * (npts - 1)):+.1f}° '
                      f'({math.degrees(inc):.3f}° 刻み、{span:.0f}°)、測距 {rmin:.2f}〜{rmax:.1f} m',
                      '' if npts >= 500 else '点が少なすぎる (A1M8 は 1 周 1080 点)'))
    valid_fracs = []
    near_angles = []
    min_valid = float('inf')
    for (am, ai, r, lo, hi) in scans:
        ok = np.isfinite(r) & (r > lo) & (r < hi)
        use = np.abs(am + ai * np.arange(len(r))) <= math.radians(fov_deg)      # この外は scan_deskew.py が捨てる
        valid_fracs.append(float(ok[use].mean()) if use.any() else 0.0)
        if ok.any():
            min_valid = min(min_valid, float(np.min(r[ok])))
        idx = np.nonzero(ok & (r < near_m))[0]
        near_angles.extend((am + ai * idx).tolist())
    vf = float(np.mean(valid_fracs))
    lvl = OK if vf >= 0.6 else (WARN if vf >= 0.3 else NG)
    out.append(Result('LiDAR の有効点の割合', lvl, f'{vf * 100:.0f}%',
                      '' if lvl == OK else
                      '返らない点が多い。開けた所 (12 m 先まで何も無い) か黒い面・窓、レンズの汚れ。壁のある所で測る'))
    if near_angles:
        ang = np.degrees(np.asarray(near_angles))
        edge = ang[np.abs(ang) >= edge_deg]
        front = ang[np.abs(ang) < edge_deg]
        frac_scans = len(near_angles) / len(scans)
        desc = []
        if len(edge):
            if (edge < 0).any():
                desc.append(f'右端 {np.min(edge[edge < 0]):.0f}〜{np.max(edge[edge < 0]):.0f}°')
            if (edge > 0).any():
                desc.append(f'左端 {np.min(edge[edge > 0]):.0f}〜{np.max(edge[edge > 0]):.0f}°')
        if len(front):
            desc.append(f'前側 {np.min(front):.0f}〜{np.max(front):.0f}°')
        msg = f'{near_m:.2f} m より近い点 1 スキャン平均 {frac_scans:.0f} 点 ({"、".join(desc)})、最小 {min_valid:.3f} m'
        if len(front) / len(scans) >= 1.0:
            out.append(Result('LiDAR の近い点 (写り込み)', NG, msg,
                              '前側 ±100° に 20 cm 以内の点がある。ケーブル・取付部品・手がスキャン面にかかっているか、'
                              '車のすぐ前に物がある。車の周り 30 cm を空けて測り直す'))
        else:
            out.append(Result('LiDAR の近い点 (写り込み)', WARN, msg,
                              '±100° より後ろに近い点がある。scan_deskew.py が ±95° の外を捨てているか (fov_deg) 見る'))
    else:
        out.append(Result('LiDAR の近い点 (写り込み)', OK, f'{near_m:.2f} m より近い点なし (最小 {min_valid:.3f} m)'))
    # 静止中の各ビームのばらつき
    same = [s[2] for s in scans if len(s[2]) == npts][-100:]
    if len(same) >= 10:
        R = np.vstack(same)
        ok = np.isfinite(R) & (R > rmin) & (R < rmax)
        keep = ok.mean(axis=0) >= 0.8
        if keep.sum() >= 10:
            Rm = np.where(ok, R, np.nan)[:, keep]
            sd = np.nanstd(Rm, axis=0)
            med_sd = float(np.nanmedian(sd))
            lvl = grade(med_sd, 0.01, 0.03)
            out.append(Result('LiDAR の静止中のばらつき', lvl, f'ビームごとの標準偏差 中央値 {med_sd * 1000:.1f} mm',
                              '' if lvl == OK else '静止しているのに揺れる。車体が動いているか取付が緩い'))
        frozen = sum(1 for i in range(1, len(same)) if np.array_equal(same[i], same[i - 1]))
        if frozen > 2:
            out.append(Result('LiDAR の更新', NG, f'同じスキャンが {frozen} 回続いた', 'rplidar_node が固まっている。起動し直す'))
    return out


def judge_status(statuses, ranges_off=(), expected_link_hz=None, check_bits=True):
    """/vehicle_status のリスト (dict に直したもの)。check_bits=False は sim (一部のビットしか立てない)。"""
    out = []
    if not statuses:
        return out
    last = statuses[-1]
    spd = np.array([s['wheel_speed_mps'] for s in statuses])
    w = float(np.max(np.abs(spd)))
    lvl = grade(w, 0.02, 0.10)
    out.append(Result('車輪速 (静止)', lvl, f'最大 {w:.3f} m/s',
                      '' if lvl == OK else '止まっているのに車輪速が出る。RPM センサの雑音・配線 (誤パルス)、または車輪が回っている'))
    if not last['rpm_ok']:
        out.append(Result('rpm_ok', NG, 'false', 'Arduino の RPM の処理が動いていない (FW の書き込みを確かめる)'))
    else:
        out.append(Result('rpm_ok', OK, 'true'))
    bits = [('tof_left_ok', 'tof_left'), ('tof_right_ok', 'tof_right'), ('tof_fl_ok', 'tof_fl'),
            ('tof_fr_ok', 'tof_fr'), ('sonar_ok', 'sonar_front'), ('sonar_rear_ok', 'sonar_rear')]
    on = []
    off = []
    for key, nm in (bits if check_bits else []):
        if ranges_off and nm.startswith(tuple(ranges_off)):
            continue
        frac = float(np.mean([bool(s[key]) for s in statuses]))
        (on if frac >= 0.9 else off).append(f'{key} {frac * 100:.0f}%')
    if off:
        tof_bad = [x for x in off if x.startswith('tof')]
        out.append(Result('距離センサの状態ビット', NG if tof_bad else WARN, '偽が多い: ' + '、'.join(off),
                          'tof_*_ok は Arduino 起動時の初期化の成否 (偽なら配線・XSHUT・電源)。sonar_ok は直近の'
                          '計測の成否 (前 4 m に何も無いと偽)。'))
    elif check_bits:
        out.append(Result('距離センサの状態ビット', OK, '、'.join(on) if on else '対象なし'))
    else:
        out.append(Result('距離センサの状態ビット', SKIP, 'sim は一部のビットしか立てないので見ない'))
    if any(s['failsafe'] for s in statuses):
        out.append(Result('failsafe', WARN, 'フェイルセーフが立った',
                          'Arduino が指令の途絶 (300 ms) を検出した。シリアルが詰まっている・arduino_bridge が止まった'))
    link = np.array([s['link_hz'] for s in statuses])
    lk = float(np.median(link))
    exp = f' (期待 {expected_link_hz:.0f})' if expected_link_hz else ''
    lvl = OK if lk >= 50 else (WARN if lk >= 30 else NG)
    out.append(Result('Arduino のリンクレート link_hz', lvl, f'{lk:.0f} フレーム/秒{exp}',
                      '' if lvl == OK else '受信が少ない。USB ケーブル・FW の版・CPU 負荷を見る (ToF 4 本で約 100、'
                      '超音波 25、RPM 20、状態 5)'))
    fe = statuses[-1]['frame_errors'] - statuses[0]['frame_errors']
    ce = statuses[-1]['checksum_errors'] - statuses[0]['checksum_errors']
    dur = max(1e-3, statuses[-1]['t'] - statuses[0]['t'])
    rate = (fe + ce) / dur
    lvl = OK if fe + ce == 0 else (WARN if rate < 1.0 else NG)
    out.append(Result('シリアルの受信エラー', lvl, f'測定中 フレーム {fe}・チェックサム {ce} (累積 {statuses[-1]["frame_errors"]}/'
                      f'{statuses[-1]["checksum_errors"]})',
                      '' if lvl == OK else 'USB の雑音 (モーター線と離す・フェライト)、ボーレートの不一致'))
    return out


def judge_camera(stats, expected_hz=None):
    """stats: [(mean, std, hash, w, h, encoding)]。"""
    out = []
    if not stats:
        return out
    means = np.array([s[0] for s in stats])
    stds = np.array([s[1] for s in stats])
    m = float(np.mean(means))
    sd = float(np.mean(stds))
    w, h, enc = stats[-1][3], stats[-1][4], stats[-1][5]
    msg = f'{w}x{h} {enc}、明るさ平均 {m:.0f}/255、コントラスト (標準偏差) {sd:.0f}'
    if sd < 3:
        out.append(Result('カメラの画像', NG, msg, '一様な画像 (真っ黒・真っ白)。レンズキャップ・露出・nvargus の不調'))
    elif m < 25 or m > 235:
        out.append(Result('カメラの画像', WARN, msg, '暗すぎ/明るすぎ。照明・露出プロファイル (/camera/active_profile)'))
    else:
        out.append(Result('カメラの画像', OK, msg))
    hashes = [s[2] for s in stats]
    same = sum(1 for i in range(1, len(hashes)) if hashes[i] == hashes[i - 1])
    if len(hashes) > 5 and same / (len(hashes) - 1) > 0.5:
        out.append(Result('カメラの更新', NG, f'同じ画像が {same}/{len(hashes) - 1} 回',
                          '画像が凍結している (同じフレームを出し続けている)。camera_node を起動し直す'))
    elif same > 3:
        out.append(Result('カメラの更新', WARN, f'同じ画像が {same} 回', '時々同じフレームが出る'))
    return out


def judge_fusion(states, use_mag=True, lidar_present=False, mag_present=False):
    """/fusion/state の dict のリスト。"""
    out = []
    if not states:
        return out
    def frac(k):
        return float(np.mean([bool(s[k]) for s in states]))
    keys = ['ok_wheel', 'ok_imu', 'ok_mag', 'ok_tof', 'ok_sonar', 'ok_lidar', 'ok_camera']
    fr = {k: frac(k) for k in keys}
    out.append(Result('融合の ok_*', SKIP, '、'.join(f'{k[3:]} {v * 100:.0f}%' for k, v in fr.items())))
    for k, req in (('ok_wheel', True), ('ok_imu', True), ('ok_lidar', lidar_present)):
        if req and fr[k] < 0.9:
            out.append(Result(k, NG, f'{fr[k] * 100:.0f}% が真',
                              '入力は来ているのに融合が信用していない (鮮度・時刻のずれ)。上の周期・遅延を見る'))
    if use_mag and mag_present and fr['ok_mag'] < 0.5:
        out.append(Result('ok_mag', WARN, f'{fr["ok_mag"] * 100:.0f}% が真',
                          '静止中は正常なことがある: auto_hard_iron が一周分の向きを集めるまで地磁気を使わない。'
                          '走らせても偽が続くなら mag_nominal_ut・mag_declination_deg を見直す'))
    dh = float(np.mean([s['data_health'] for s in states]))
    lvl = OK if dh >= 0.8 else (WARN if dh >= 0.5 else NG)
    age = float(np.median([s['worst_age_s'] for s in states]))
    src = int(np.median([s['range_sources'] for s in states]))
    drop = states[-1]['n_dropped'] - states[0]['n_dropped']
    out.append(Result('融合の data_health', lvl, f'{dh:.2f} (測距の本数 {src}、最古のデータ {age * 1000:.0f} ms、'
                      f'測定中に古くて捨てた {drop} 通)',
                      '' if lvl == OK else 'MPPI・計画は data_health を速度に掛ける。低いと遅く走る。測距の本数と鮮度を見る'))
    return out


def judge_tf(frame_id, tf_xyz_yaw, mount=None):
    """LiDAR の frame と base_link からの TF。tf_xyz_yaw は (x,y,z,yaw) か None。"""
    if frame_id in ('base_link', ''):
        return Result('base_link → LiDAR の TF', OK, f"frame_id '{frame_id}' (TF 不要)")
    if tf_xyz_yaw is None:
        return Result('base_link → LiDAR の TF', NG, f"base_link → '{frame_id}' の TF が無い",
                      'lidar.launch.py の static_transform_publisher (base_link_to_laser) が動いていない。RViz が /scan を描けない')
    x, y, z, yaw = tf_xyz_yaw
    msg = f'x {x:+.3f} y {y:+.3f} z {z:+.3f} m、yaw {math.degrees(yaw):+.1f}°'
    if mount is not None and (abs(mount[0] - x) > 1e-3 or abs(mount[1] - y) > 1e-3):
        return Result('base_link → LiDAR の TF', WARN, msg + f' (fusion の lidar_mount_* は x {mount[0]:+.3f} y {mount[1]:+.3f})',
                      'TF と融合の取付位置が違う。lidar.launch.py は fusion.yaml を読むので、ビルドし直して起動し直す')
    if abs(x) < 1e-6 and abs(y) < 1e-6:
        return Result('base_link → LiDAR の TF', WARN, msg + ' (取付位置が 0 のまま)',
                      'fusion.yaml の lidar_mount_x_m を実測して入れる (docs/calibration.md 0b.)。前に付けたまま 0 だと壁を遠くに置く')
    return Result('base_link → LiDAR の TF', OK, msg)


# =====================================================================
# 設定ファイル
# =====================================================================
_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.normpath(os.path.join(_HERE, '..', 'src'))


def load_pkg_yaml(pkg, rel):
    """インストール側 (ノードが読む方) を優先し、無ければ src を読む。(dict, path)"""
    paths = []
    try:
        from ament_index_python.packages import get_package_share_directory
        paths.append(os.path.join(get_package_share_directory(pkg), rel))
    except Exception:      # noqa: BLE001
        pass
    paths.append(os.path.join(_SRC, pkg, rel))
    for p in paths:
        try:
            with open(p) as f:
                return yaml.safe_load(f), p
        except Exception:  # noqa: BLE001
            continue
    return None, None


# =====================================================================
# ROS 側
# =====================================================================
def _stamp_s(st):
    return st.sec + st.nanosec * 1e-9


class Collector:
    """トピックを購読して溜める。phase を切り替えると別の箱に溜まる。"""

    def __init__(self, node, args):
        from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy,
                               qos_profile_sensor_data)
        from sensor_msgs.msg import Imu, MagneticField, Temperature, Range, LaserScan, Image
        from std_msgs.msg import Bool, Float32
        from rcl_interfaces.msg import Log
        from minicar_msgs.msg import VehicleStatus, FusionState
        self.node = node
        self.lock = threading.Lock()
        self.phase = 'static'
        self.data = defaultdict(lambda: defaultdict(list))
        self.logs = []
        self.args = args
        sq = qos_profile_sensor_data
        sub = node.create_subscription
        sub(Imu, '/imu/data_raw', self.cb_imu, sq)
        sub(MagneticField, '/imu/mag', lambda m: self.cb_mag('mag', m), sq)
        sub(MagneticField, '/imu/mag_raw', lambda m: self.cb_mag('mag_raw', m), sq)
        sub(Temperature, '/imu/temp', self.cb_temp, sq)
        sub(Bool, '/imu/ok', lambda m: self.put('imu_ok', bool(m.data)), sq)
        sub(Bool, '/imu/is_still', lambda m: self.put('imu_still', bool(m.data)), sq)
        sub(Float32, '/imu/yaw', lambda m: self.put('imu_yaw', float(m.data)), sq)
        for nm in RANGE_NAMES:
            sub(Range, f'/sensors/{nm}', lambda m, nm=nm: self.cb_range(nm, m), sq)
        sub(Float32, '/sensors/wheel_distance', lambda m: self.put('wheel_dist', float(m.data)), sq)
        sub(VehicleStatus, '/vehicle_status', self.cb_status, sq)
        if not args.no_lidar:
            sub(LaserScan, '/scan', self.cb_scan, sq)
        if not args.no_camera:
            sub(Image, '/camera/image_raw', self.cb_image, sq)
            sub(Bool, '/camera/ok', lambda m: self.put('camera_ok', bool(m.data)), sq)
            sub(Float32, '/camera/brightness', lambda m: self.put('camera_bright', float(m.data)), sq)
        sub(FusionState, '/fusion/state', self.cb_fusion, sq)
        # /rosout は transient_local で、各ノードの過去のログ (起動時の「バイアス確定」等) も届く
        rq = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub(Log, '/rosout', self.cb_log, rq)

    def now(self):
        return time.monotonic()

    def ros_now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def put(self, key, value, stamp=None):
        t = self.now()
        with self.lock:
            d = self.data[self.phase]
            d[key + '#t'].append(t)
            d[key].append(value)
            if stamp is not None:
                d[key + '#lat'].append(self.ros_now() - stamp)

    def cb_imu(self, m):
        a = m.linear_acceleration
        g = m.angular_velocity
        self.put('imu', (a.x, a.y, a.z, g.x, g.y, g.z, _stamp_s(m.header.stamp)), _stamp_s(m.header.stamp))

    def cb_mag(self, key, m):
        f = m.magnetic_field
        self.put(key, (f.x * 1e6, f.y * 1e6, f.z * 1e6), _stamp_s(m.header.stamp))

    def cb_temp(self, m):
        self.put('temp', float(m.temperature))

    def cb_range(self, nm, m):
        self.put('range_' + nm, (float(m.range), float(m.min_range), float(m.max_range), m.header.frame_id),
                 _stamp_s(m.header.stamp))

    def cb_status(self, m):
        self.put('status', dict(
            t=self.now(), armed=m.armed, failsafe=m.failsafe, tof_left_ok=m.tof_left_ok, tof_right_ok=m.tof_right_ok,
            sonar_ok=m.sonar_ok, rpm_ok=m.rpm_ok, tof_fl_ok=m.tof_fl_ok, tof_fr_ok=m.tof_fr_ok,
            sonar_rear_ok=m.sonar_rear_ok, steer_pwm_us=m.steer_pwm_us, throttle_pwm_us=m.throttle_pwm_us,
            wheel_speed_mps=float(m.wheel_speed_mps), frame_errors=m.frame_errors,
            checksum_errors=m.checksum_errors, link_hz=float(m.link_hz)), _stamp_s(m.header.stamp))

    def cb_scan(self, m):
        self.put('scan', (m.angle_min, m.angle_increment, np.asarray(m.ranges, dtype=np.float32),
                          m.range_min, m.range_max, m.header.frame_id), _stamp_s(m.header.stamp))

    def cb_image(self, m):
        try:
            buf = np.frombuffer(bytes(m.data), dtype=np.uint8)
            sub = buf[::97]
            mean, sd = float(np.mean(sub)), float(np.std(sub))
            hsh = hash(sub.tobytes())
        except Exception:  # noqa: BLE001
            mean, sd, hsh = 0.0, 0.0, 0
        self.put('image', (mean, sd, hsh, m.width, m.height, m.encoding), _stamp_s(m.header.stamp))

    def cb_fusion(self, m):
        self.put('fusion', dict(
            ok_wheel=m.ok_wheel, ok_imu=m.ok_imu, ok_mag=m.ok_mag, ok_tof=m.ok_tof, ok_sonar=m.ok_sonar,
            ok_lidar=m.ok_lidar, ok_camera=m.ok_camera, data_health=float(m.data_health),
            worst_age_s=float(m.worst_age_s), range_sources=int(m.range_sources), n_dropped=int(m.n_dropped),
            yaw=float(m.yaw_rad)), _stamp_s(m.header.stamp))

    def cb_log(self, m):
        with self.lock:
            self.logs.append((m.name, int(m.level), m.msg, _stamp_s(m.stamp)))

    def get(self, phase, key):
        with self.lock:
            return list(self.data[phase][key])

    def set_phase(self, phase):
        with self.lock:
            self.phase = phase
            self.data[phase].clear()


def get_params(node, fqn, names, timeout=2.0):
    """他のノードのパラメータを読む。読めなければ {}。"""
    from rcl_interfaces.srv import GetParameters
    cli = node.create_client(GetParameters, fqn.rstrip('/') + '/get_parameters')
    try:
        if not cli.wait_for_service(timeout_sec=timeout):
            return {}
        req = GetParameters.Request()
        req.names = list(names)
        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        if not fut.done() or fut.result() is None:
            return {}
        out = {}
        for nm, v in zip(names, fut.result().values):
            t = v.type
            val = {1: v.bool_value, 2: v.integer_value, 3: v.double_value, 4: v.string_value,
                   6: list(v.bool_array_value), 7: list(v.integer_array_value),
                   8: list(v.double_array_value), 9: list(v.string_array_value)}.get(t)
            if t != 0:
                out[nm] = val
        return out
    finally:
        node.destroy_client(cli)


class Actuator:
    """/actuator_cmd を 20 Hz で出す。stop() は必ずニュートラル + ディスアーム。"""

    def __init__(self, node):
        from minicar_msgs.msg import DriveCommand
        self.DriveCommand = DriveCommand
        self.node = node
        self.pub = node.create_publisher(DriveCommand, '/actuator_cmd', 10)
        self.steer = 0.0
        self.thr = 0.0
        self.active = False
        self.timer = node.create_timer(0.05, self._tick)

    def _msg(self, steer, thr, disarm=False):
        m = self.DriveCommand()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.source = 'hw_live_check'
        m.priority = 0
        m.use_raw_throttle = True
        m.steer_norm = float(steer)
        m.throttle_norm = float(thr)
        m.disarm = bool(disarm)
        return m

    def _tick(self):
        if self.active:
            self.pub.publish(self._msg(self.steer, self.thr))

    def set(self, steer, thr):
        self.steer = max(-1.0, min(1.0, steer))
        self.thr = max(-0.3, min(0.3, thr))     # 点検で 0.3 を超えることはない
        self.active = True

    def stop(self):
        self.active = False
        self.steer = self.thr = 0.0
        for _ in range(5):
            self.pub.publish(self._msg(0.0, 0.0))
            time.sleep(0.02)
        for _ in range(5):
            self.pub.publish(self._msg(0.0, 0.0, disarm=True))
            time.sleep(0.02)


class LiveCheck:

    def __init__(self, args):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        self.rclpy = rclpy
        self.args = args
        # rclpy の SIGINT ハンドラは Ctrl-C で先に context を閉じ、その後はニュートラルを送れなくなる
        # (実測: 舵を切ったままの指令が最後になった)。Python の KeyboardInterrupt に任せる
        try:
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        except (ImportError, TypeError):
            rclpy.init()
        self.node = rclpy.create_node('hw_live_check')
        self.col = Collector(self.node, args)
        self.exec = MultiThreadedExecutor(num_threads=3)
        self.exec.add_node(self.node)
        self.th = threading.Thread(target=self.exec.spin, daemon=True)
        self.th.start()
        self.results = []
        self.actuator = None
        self.tf_buffer = None
        try:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node, spin_thread=False)
        except Exception:  # noqa: BLE001
            pass

    # ---------------------------------------------------------------
    def add(self, section, res):
        if isinstance(res, Result):
            res = [res]
        for r in res:
            r.section = section
            self.results.append(r)

    def publishers(self, topic):
        try:
            return [(i.node_name, i.node_namespace) for i in self.node.get_publishers_info_by_topic(topic)
                    if i.node_name != 'hw_live_check']
        except Exception:  # noqa: BLE001
            return []

    def pub_node(self, topic):
        p = self.publishers(topic)
        if not p:
            return None
        nm, ns = p[0]
        return nm, (ns.rstrip('/') + '/' + nm) if ns else '/' + nm

    def ask(self, prompt):
        try:
            return input(prompt).strip().lower()
        except EOFError:
            return ''

    # ---------------------------------------------------------------
    def discover(self):
        time.sleep(1.5)
        self.nodes = {}
        for topic in ('/imu/data_raw', '/scan', '/camera/image_raw', '/vehicle_status', '/fusion/state',
                      '/sensors/tof_left'):
            self.nodes[topic] = self.pub_node(topic)
        self.is_sim = any(v and v[0] == 'vehicle_sim' for v in self.nodes.values())
        P = {}
        want = {
            'arduino_bridge': ['ranges_off', 'publish_rate_hz', 'steer_center_us', 'steer_left_us', 'steer_right_us'],
            'mpu9250_node': ['rate_hz', 'enable_magnetometer', 'still_gyro_sd'],
            'camera_node': ['publish_rate_hz'],
            'sensor_fusion': ['use_magnetometer', 'mag_nominal_ut', 'mag_magnitude_tol', 'mag_declination_deg',
                              'mag_max_innovation_deg', 'lidar_mount_x_m', 'lidar_mount_y_m', 'rate_hz'],
            'vehicle_sim': ['lidar_rate_hz', 'odom_rate_hz', 'cam_rate_hz', 'publish_mag', 'range_sensors',
                            'range_flaky', 'use_lidar'],
            'surface_estimator': ['slope_pitch_th'],
        }
        all_nodes = {}
        try:
            for nm, ns in self.node.get_node_names_and_namespaces():
                all_nodes[nm] = (ns.rstrip('/') + '/' + nm) if ns != '/' else '/' + nm
        except Exception:  # noqa: BLE001
            pass
        self.all_nodes = all_nodes
        for nm, keys in want.items():
            fqn = all_nodes.get(nm)
            P[nm] = get_params(self.node, fqn, keys) if fqn else {}
        self.params = P
        # 設定ファイル (パラメータが引けないとき・較正値)
        fus, _ = load_pkg_yaml('minicar_fusion', 'config/fusion.yaml')
        self.fusion_cfg = (fus or {}).get('sensor_fusion', {}).get('ros__parameters', {})
        loc, _ = load_pkg_yaml('minicar_localization', 'config/localization.yaml')
        self.loc_cfg = (loc or {}).get('mpu9250_node', {}).get('ros__parameters', {})
        hw, _ = load_pkg_yaml('minicar_hw', 'config/hw_params.yaml')
        self.hw_cfg = (hw or {}).get('arduino_bridge', {}).get('ros__parameters', {})
        self.cam_cfg = (hw or {}).get('camera_node', {}).get('ros__parameters', {})
        mc, self.mag_calib_path = load_pkg_yaml('minicar_localization', 'config/mag_calib.yaml')
        ac, self.accel_calib_path = load_pkg_yaml('minicar_localization', 'config/accel_calib.yaml')
        self.mag_calib_default = None
        if mc:
            try:
                self.mag_calib_default = is_default_mag_calib(np.array(mc['mag_offset'], float),
                                                              np.array(mc['mag_softiron_matrix'], float))
            except Exception:  # noqa: BLE001
                pass
        self.accel_calibrated = None
        if ac:
            try:
                self.accel_calibrated = not (np.allclose(ac['accel_scale'], 1.0) and np.allclose(ac['accel_bias'], 0.0))
            except Exception:  # noqa: BLE001
                pass
        ro = P['arduino_bridge'].get('ranges_off', self.hw_cfg.get('ranges_off', []))
        self.ranges_off = tuple(x for x in (ro or []) if x)
        with self.col.lock:
            nlog = len(self.col.logs)
        print(f'  ノード {len(all_nodes)} 個、/rosout のログ {nlog} 件、ranges_off: {", ".join(self.ranges_off) or "なし"}')
        if self.is_sim:
            vs = P['vehicle_sim']
            flaky = vs.get('range_flaky', '')
            print(f'  sim (vehicle_sim) を検出: 期待の周期は sim の値で見る'
                  f'{"、range_flaky=" + flaky if flaky else ""}')

    def fparam(self, key, default):
        return self.params['sensor_fusion'].get(key, self.fusion_cfg.get(key, default))

    def expected(self, key):
        """トピックの期待周期 [Hz]。"""
        sim = self.is_sim
        vs = self.params.get('vehicle_sim', {})
        if key == 'scan':
            return float(vs.get('lidar_rate_hz', 7.2)) if sim else LIDAR_HZ
        if key == 'imu':
            if sim:
                return float(vs.get('odom_rate_hz', 50.0))
            return float(self.params['mpu9250_node'].get('rate_hz', self.loc_cfg.get('rate_hz', 100.0)))
        if key == 'mag':
            return 20.0 if sim else min(100.0, self.expected('imu'))
        if key == 'image':
            if sim:
                return float(vs.get('cam_rate_hz', 20.0))
            return float(self.params['camera_node'].get('publish_rate_hz', self.cam_cfg.get('publish_rate_hz', 30.0)))
        if key == 'status':
            return 20.0 if sim else BRIDGE_STATUS_HZ
        if key == 'wheel_dist':
            return 20.0 if sim else FW_RPM_HZ
        if key.startswith('range_tof'):
            return 20.0 if sim else FW_TOF_HZ
        if key.startswith('range_sonar'):
            return 20.0 if sim else FW_SONAR_HZ
        if key == 'fusion':
            return float(self.fparam('rate_hz', 15.0))
        if key == 'temp':
            return 1.0
        return None

    # ---------------------------------------------------------------
    def measure(self, phase, dur, label):
        self.col.set_phase(phase)
        t0 = time.monotonic()
        tty = sys.stdout.isatty()
        if not tty:
            print(f'  {label} ({dur:.0f} 秒)', flush=True)
        while time.monotonic() - t0 < dur:
            left = dur - (time.monotonic() - t0)
            if tty:
                print(f'\r  {label}: 残り {left:4.1f} 秒 ', end='', flush=True)
            time.sleep(0.2)
        if tty:
            print('\r' + ' ' * 40 + '\r', end='')

    def static_phase(self):
        a = self.args
        for attempt in range(3):
            print(f'■ 静止点検 {a.duration:.0f} 秒 (車に触れない・動かさない)')
            self.measure('static', a.duration, '測定中')
            imu = np.array(self.col.get('static', 'imu')).reshape(-1, 7)
            st = self.col.get('static', 'status')
            moved, why = motion_check(imu[:, 3:6] if len(imu) else [],
                                      np.linalg.norm(imu[:, 0:3], axis=1) if len(imu) else [],
                                      [s['wheel_speed_mps'] for s in st])
            self.moved = moved
            self.moved_why = why
            if not moved:
                return
            print(f'  ★ 静止していなかった: {why}')
            if attempt < 2 and sys.stdin.isatty() and self.ask('  測り直しますか? [Y/n] ') != 'n':
                continue
            return

    # ---------------------------------------------------------------
    def judge_static(self):
        a = self.args
        C = self.col
        dur = a.duration
        moved_note = ' (動いていたので参考値)' if self.moved else ''

        def rate(sec, key, label, topic, required=True, ok_ratio=0.8, warn_ratio=0.5, hint=''):
            tt = C.get('static', key + '#t')
            r = judge_rate(f'{label} {topic}', tt, self.expected(key), required=required, ok_ratio=ok_ratio,
                           warn_ratio=warn_ratio, duration_s=dur, absent_hint=hint)
            self.add(sec, r)
            lat = C.get('static', key + '#lat')
            if lat:
                self.add(sec, judge_latency(f'{label} の遅延', lat))
            return len(tt) > 0

        if self.moved:
            self.add('静止', Result('静止していたか', WARN, self.moved_why,
                                    '静止を前提にした点検 (IMU・地磁気・距離のばらつき・車輪速) は参考値。車を置いて測り直す'))
        else:
            self.add('静止', Result('静止していたか', OK, '車輪速・IMU とも静止'))

        # ---------------- IMU ----------------
        S = 'IMU'
        imu_on = rate(S, 'imu', 'IMU', '/imu/data_raw', hint='mpu9250_node が起動しているか。I2C (check_hw.sh で 0x68)')
        imu = np.array(C.get('static', 'imu')).reshape(-1, 7)
        if imu_on and len(imu) >= 20:
            acc, gyr = imu[:, 0:3], imu[:, 3:6]
            bias_ready = self.log_bias_ready()
            for r in judge_accel_norm(acc, self.accel_calibrated):
                r.msg += moved_note
                self.add(S, r)
            slope_th = float(self.params.get('surface_estimator', {}).get('slope_pitch_th', 0.055))
            self.add(S, judge_gravity(acc, slope_th))
            sgsd = float(self.params['mpu9250_node'].get('still_gyro_sd', self.loc_cfg.get('still_gyro_sd', 0.010)))
            for r in judge_gyro(gyr, bias_ready, sgsd):
                r.msg += moved_note
                self.add(S, r)
            yaw = C.get('static', 'imu_yaw')
            yt = C.get('static', 'imu_yaw#t')
            if len(yaw) > 10 and not self.is_sim:
                drift = wrap_pi(circ_mean(yaw[-5:]) - circ_mean(yaw[:5]))
                self.add(S, judge_yaw_drift(drift, yt[-1] - yt[0], '(/imu/yaw) '))
            else:
                st = imu[:, 6]
                dt = np.clip(np.diff(st), 0.0, 0.2)
                drift = float(np.sum(gyr[1:, 2] * dt))
                self.add(S, judge_yaw_drift(drift, float(st[-1] - st[0]), '(ジャイロ z の積分) '))
            self.add(S, judge_frozen('IMU の凍結', imu[:, 0:6]))
            if bias_ready is True:
                self.add(S, Result('バイアス推定', OK, 'ログに「ジャイロバイアス確定」あり'))
            elif bias_ready is False:
                self.add(S, Result('バイアス推定', NG, 'ログに「ジャイロバイアス推定中」が出続けている (未確定)',
                                   '静止させて待つ。進まなければ still_gyro_sd / still_accel_sd とジャイロの雑音を見る'))
            elif not self.is_sim:
                self.add(S, Result('バイアス推定', SKIP, '/rosout から分からない (起動時のログは 10 秒で消える)',
                                   'ジャイロの静止時の残りが OK なら確定している'))
            still = C.get('static', 'imu_still')
            if still:
                fr = float(np.mean(still))
                self.add(S, Result('静止判定 /imu/is_still', OK if fr >= 0.8 or self.moved else WARN,
                                   f'{fr * 100:.0f}% が静止',
                                   '' if fr >= 0.8 or self.moved else
                                   '止まっているのに静止と判定されない = バイアスの追従・推定が止まる。雑音か、加速度較正後のノルムのずれ'))
        self.add(S, judge_temp(C.get('static', 'temp')))
        ok = C.get('static', 'imu_ok')
        if ok:
            nf = sum(1 for x in ok if not x)
            self.add(S, Result('/imu/ok', NG if nf else OK, f'{len(ok) - nf}/{len(ok)} が真',
                               'I2C が切れて再接続を試みている。配線・電源 (ログに「再接続」)' if nf else ''))
        self.add(S, self.judge_logs('mpu9250_node'))

        # ---------------- 地磁気 ----------------
        S = '地磁気'
        enable_mag = self.params['mpu9250_node'].get('enable_magnetometer', self.loc_cfg.get('enable_magnetometer', True))
        use_mag = bool(self.fparam('use_magnetometer', True))
        mag_on = rate(S, 'mag', '地磁気', '/imu/mag', required=bool(enable_mag) and use_mag, ok_ratio=0.4, warn_ratio=0.15,
                      hint='enable_magnetometer: true なのに来ない = AK8963 の初期化失敗 (ログ)。融合は地磁気なしで動く')
        mag = np.array(C.get('static', 'mag')).reshape(-1, 3)
        if mag_on and len(mag) >= 10:
            acc_mean = np.mean(imu[:, 0:3], axis=0) if len(imu) else None
            res = judge_mag_static(mag, acc_mean, self.mag_calib_default,
                                   float(self.fparam('mag_nominal_ut', 46.0)), float(self.fparam('mag_magnitude_tol', 0.45)))
            for r in res:
                if r.name == '地磁気の静止中の安定性':
                    r.msg += moved_note
            self.add(S, res)
            raw = np.array(C.get('static', 'mag_raw')).reshape(-1, 3)
            self.add(S, judge_mag_vs_raw(mag, raw, self.mag_calib_default))
            self.add(S, judge_frozen('地磁気の凍結', mag))
            if a.heading_deg is not None:
                self.add(S, judge_mag_heading(mag, a.heading_deg, float(self.fparam('mag_declination_deg', 0.0)),
                                              float(self.fparam('mag_max_innovation_deg', 35.0))))
        elif a.heading_deg is not None:
            self.add(S, Result('方位と地図の向き', SKIP, '地磁気が来ていない'))
        self.add(S, Result('融合での使い方', SKIP,
                           f'sensor_fusion use_magnetometer={use_mag}、mag_nominal_ut={self.fparam("mag_nominal_ut", 46.0)}、'
                           f'mag_declination_deg={self.fparam("mag_declination_deg", 0.0)}'))

        # ---------------- LiDAR ----------------
        S = 'LiDAR'
        if a.no_lidar:
            self.add(S, Result('LiDAR', SKIP, '--no-lidar'))
        else:
            hint = ('rplidar_node と scan_deskew.py が起動しているか (race.launch.py の use_lidar)。check_hw.sh で USB を見る。'
                    'LiDAR 無しで走るなら --no-lidar')
            if self.is_sim and str(self.params['vehicle_sim'].get('use_lidar', '')).lower() == 'false':
                hint = 'sim を use_lidar:=false で起動している'
            if rate(S, 'scan', 'LiDAR', '/scan', hint=hint):
                scans = C.get('static', 'scan')
                self.add(S, judge_lidar([s[:5] for s in scans]))
                frame = scans[-1][5]
                self.add(S, judge_tf(frame, self.lookup_tf('base_link', frame),
                                     (float(self.fparam('lidar_mount_x_m', 0.0)), float(self.fparam('lidar_mount_y_m', 0.0)))))
            self.add(S, self.judge_logs('rplidar_node'))

        # ---------------- ToF・超音波 ----------------
        S = '距離センサ'
        if self.ranges_off:
            self.add(S, Result('ranges_off', SKIP, '外したセンサ: ' + ', '.join(self.ranges_off)))
        status = C.get('static', 'status')
        last_st = status[-1] if status else None
        for nm in RANGE_NAMES:
            if self.ranges_off and nm.startswith(self.ranges_off):
                continue
            key = 'range_' + nm
            on = rate(S, key, nm, f'/sensors/{nm}', ok_ratio=0.6, warn_ratio=0.3,
                      hint='arduino_bridge が起動しているか・FW の版 (ログ)。不安定で外すなら hw_params.yaml の ranges_off')
            if on:
                rr = C.get('static', key)
                bitkey = {'tof_left': 'tof_left_ok', 'tof_right': 'tof_right_ok', 'tof_fl': 'tof_fl_ok',
                          'tof_fr': 'tof_fr_ok', 'sonar_front': 'sonar_ok', 'sonar_rear': 'sonar_rear_ok'}[nm]
                frames = {x[3] for x in rr}
                if frames != {nm}:
                    self.add(S, Result(f'{nm} の frame_id', WARN, ', '.join(sorted(frames)), 'トピック名と frame_id が違う'))
                res = judge_range(nm, [x[0] for x in rr], rr[-1][1], rr[-1][2], sonar=nm.startswith('sonar'),
                                  status_ok=(None if (self.is_sim or last_st is None) else bool(last_st[bitkey])))
                for r in res:
                    r.msg += moved_note
                self.add(S, res)
        self.add(S, Result('左右の取り違え', SKIP, '自動では分からない',
                           '手を左に近づけて ros2 topic echo /sensors/tof_left の値が下がるか (右・斜め・前後も同じ)'))

        # ---------------- 車輪速・Arduino ----------------
        S = 'Arduino・車輪速'
        rate(S, 'status', '車両状態', '/vehicle_status', hint='arduino_bridge が起動しているか')
        rate(S, 'wheel_dist', '車輪距離', '/sensors/wheel_distance')
        if status:
            self.add(S, judge_status(status, self.ranges_off, check_bits=not self.is_sim))
            wd = C.get('static', 'wheel_dist')
            if wd:
                tot = float(np.sum(np.abs(wd)))
                self.add(S, Result('車輪距離の積算 (静止)', grade(tot, 0.005, 0.05), f'{tot * 1000:.1f} mm',
                                   '' if tot <= 0.005 else '止まっているのに距離が増える = 誤パルス'))
        self.add(S, self.judge_logs('arduino_bridge'))

        # ---------------- カメラ ----------------
        S = 'カメラ'
        if a.no_camera:
            self.add(S, Result('カメラ', SKIP, '--no-camera'))
        else:
            if rate(S, 'image', 'カメラ', '/camera/image_raw',
                    hint='camera_node が起動しているか。nvargus-daemon (sudo systemctl restart nvargus-daemon)。'
                         'sim は use_camera:=false が既定。積まないなら --no-camera'):
                self.add(S, judge_camera(C.get('static', 'image')))
            cok = C.get('static', 'camera_ok')
            if cok:
                nf = sum(1 for x in cok if not x)
                self.add(S, Result('/camera/ok', NG if nf else OK, f'{len(cok) - nf}/{len(cok)} が真',
                                   'フレームが取れていない時間がある' if nf else ''))
            self.add(S, self.judge_logs('camera_node'))

        # ---------------- 融合 ----------------
        S = '融合'
        if rate(S, 'fusion', '融合', '/fusion/state', required=False,
                hint='sensor_fusion が起動していない (calibration.launch.py では起動しないので正常)'):
            self.add(S, judge_fusion(C.get('static', 'fusion'), use_mag=use_mag,
                                     lidar_present=bool(C.get('static', 'scan#t')),
                                     mag_present=bool(C.get('static', 'mag#t'))))

    # ---------------------------------------------------------------
    def node_logs(self, name):
        with self.col.lock:
            return [x for x in self.col.logs if x[0].split('.')[-1] == name or x[0].endswith(name)]

    def log_bias_ready(self):
        # /rosout の履歴は lifespan 10 秒 (Humble の既定) なので、起動時の「確定」は届かないことが多い。
        # 「推定中」は確定するまで 5 秒ごとに出るので、測定中にそれが出ていれば未確定と言える
        logs = self.node_logs('mpu9250_node')
        if not logs:
            return None
        last_conn = max([i for i, l in enumerate(logs) if 'IMU 接続' in l[2]] or [-1])
        after = logs[last_conn + 1:]
        if any('ジャイロバイアス確定' in l[2] for l in after):
            return True
        if any('ジャイロバイアス推定中' in l[2] for l in after):
            return False
        return None

    def judge_logs(self, name):
        logs = self.node_logs(name)
        if not logs:
            return Result(f'{name} のログ', SKIP, '/rosout から届かない (ノードが無いか、ログの履歴なし)')
        warn = [l for l in logs if l[1] >= 30]     # WARN=30, ERROR=40, FATAL=50
        err = [l for l in logs if l[1] >= 40]
        keys = ('再接続', '繋がりません', '読み出し失敗', '初期化失敗', 'バージョンが違う', '開けません', '未知のチャンネル',
                '大きすぎ', 'シリアル')
        hot = [l for l in warn if any(k in l[2] for k in keys)]
        lines = '; '.join(l[2].strip().replace('\n', ' ')[:90] for l in (hot or warn)[-3:])
        if err or hot:
            return Result(f'{name} のログ', NG if err else WARN, f'警告 {len(warn)}・エラー {len(err)} 件: {lines}',
                          'ログ全体は ros2 launch の端末か ~/.ros/log を見る')
        if warn:
            return Result(f'{name} のログ', WARN, f'警告 {len(warn)} 件: {lines}')
        return Result(f'{name} のログ', OK, f'{len(logs)} 件、警告なし')

    def lookup_tf(self, parent, child):
        if self.tf_buffer is None:
            return None
        import rclpy.time
        from rclpy.duration import Duration
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            try:
                tr = self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time(), timeout=Duration(seconds=0.2))
                t = tr.transform.translation
                q = tr.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return (t.x, t.y, t.z, yaw)
            except Exception:  # noqa: BLE001
                time.sleep(0.1)
        return None

    # ---------------------------------------------------------------
    def mag_turn(self):
        S = '地磁気'
        if not self.col.get('static', 'mag#t'):
            self.add(S, Result('回転の向き (地磁気 vs ジャイロ)', SKIP, '地磁気が来ていない'))
            return
        print('\n■ 地磁気の回転の点検: 車を床に置いたまま、手で**左回り (上から見て反時計回り)** に 90〜180° を')
        print('  5〜10 秒かけてゆっくり回す。鉄の机・PC から 50 cm 以上離すこと。')
        if self.ask('  Enter で開始 (やめるなら n): ') == 'n':
            self.add(S, Result('回転の向き (地磁気 vs ジャイロ)', SKIP, '取りやめ'))
            return
        self.measure('turn', self.args.turn_s, '回してください')
        imu = np.array(self.col.get('turn', 'imu')).reshape(-1, 7)
        mag = np.array(self.col.get('turn', 'mag')).reshape(-1, 3)
        if len(imu) < 20 or len(mag) < 10:
            self.add(S, Result('回転の向き (地磁気 vs ジャイロ)', NG, 'データが来ない'))
            return
        st = imu[:, 6]
        dt = np.clip(np.diff(st), 0.0, 0.2)
        d_gyro = float(np.sum(imu[1:, 5] * dt))
        heads = np.unwrap([mag_heading(x, y) for x, y in mag[:, :2]])
        k = max(1, len(heads) // 20)
        d_mag = float(np.mean(heads[-k:]) - np.mean(heads[:k]))
        self.add(S, judge_mag_turn(d_gyro, d_mag, np.hypot(mag[:, 0], mag[:, 1]), user_ccw=True))

    # ---------------------------------------------------------------
    def can_actuate(self, what):
        others = self.publishers('/actuator_cmd')
        if others:
            names = ', '.join(n for n, _ in others)
            self.add('アクチュエータ', Result(what, NG, f'/actuator_cmd を他のノード ({names}) が出している',
                                           'cmd_arbiter と取り合うので実行しない。calibration.launch.py で起動し直して試す'))
            return False
        if not self.publishers('/vehicle_status'):
            self.add('アクチュエータ', Result(what, NG, 'arduino_bridge (/vehicle_status) が居ない', ''))
            return False
        print(f'\n■ {what}: ★車体を台に載せて車輪を浮かせること★ (車輪が床に着いていると走り出す)')
        if self.ask('  車輪を浮かせましたか? 浮かせたら yes と入力: ') != 'yes':
            self.add('アクチュエータ', Result(what, SKIP, '確認が取れないので実行しない'))
            return False
        if self.actuator is None:
            self.actuator = Actuator(self.node)
        return True

    def hold(self, phase, steer, thr, dur, label):
        self.actuator.set(steer, thr)
        self.measure(phase, dur, label)

    def motor_test(self):
        S = '地磁気'
        if not self.col.get('static', 'mag#t'):
            self.add(S, Result('モーターと地磁気', SKIP, '地磁気が来ていない'))
            return
        if not self.can_actuate('モーター電流と地磁気 (--motor-test)'):
            return
        thr = abs(self.args.motor_throttle)
        try:
            self.hold('m_base', 0.0, 0.0, 3.0, 'ニュートラル (基準)')
            self.hold('m_thr', 0.0, thr, 4.0, f'スロットル {thr:.2f}')
            self.hold('m_after', 0.0, 0.0, 3.0, 'ニュートラル (戻し)')
            self.hold('m_left', 1.0, 0.0, 1.5, 'ステア左')
            self.hold('m_right', -1.0, 0.0, 1.5, 'ステア右')
        finally:
            self.actuator.stop()
        C = self.col
        phases = {'base': C.get('m_base', 'mag'), f'スロットル {thr:.2f}': C.get('m_thr', 'mag')[10:],
                  '戻し (止めた後)': C.get('m_after', 'mag')[10:], 'ステア左右': C.get('m_left', 'mag') + C.get('m_right', 'mag')}
        self.add(S, judge_mag_motor(phases))
        ws = [s['wheel_speed_mps'] for s in C.get('m_thr', 'status')]
        w = float(np.mean(ws[len(ws) // 2:])) if ws else 0.0
        if w < 0.05:
            self.add(S, Result('モーターが回ったか', WARN, f'車輪速 {w:.2f} m/s',
                               '回っていないなら電流の影響は測れていない。--motor-throttle を上げるか --actuators で確かめる'))
        else:
            self.add(S, Result('モーターが回ったか', OK, f'車輪速 {w:.2f} m/s'))
        imu_b = np.array(C.get('m_base', 'imu')).reshape(-1, 7)
        imu_t = np.array(C.get('m_thr', 'imu')).reshape(-1, 7)
        if len(imu_b) > 10 and len(imu_t) > 10:
            gb = float(np.max(np.std(imu_b[:, 3:6], axis=0)))
            gt = float(np.max(np.std(imu_t[:, 3:6], axis=0)))
            ab = float(np.std(np.linalg.norm(imu_b[:, 0:3], axis=1)))
            at = float(np.std(np.linalg.norm(imu_t[:, 0:3], axis=1)))
            sgsd = float(self.params['mpu9250_node'].get('still_gyro_sd', 0.010))
            lvl = OK if gt < sgsd else WARN
            self.add('IMU', Result('モーター回転中の振動', lvl,
                                   f'ジャイロの雑音 {gb:.4f} → {gt:.4f} rad/s、加速度 {ab:.3f} → {at:.3f} m/s²',
                                   '' if lvl == OK else '空転の振動で静止判定の閾値を超える。IMU の防振 (ゲルテープ) を考える'))

    def actuators(self):
        S = 'アクチュエータ'
        if not self.can_actuate('ステア・スロットル (--actuators)'):
            return
        hp = self.params['arduino_bridge']
        c = int(hp.get('steer_center_us', self.hw_cfg.get('steer_center_us', 1500)))
        left = int(hp.get('steer_left_us', self.hw_cfg.get('steer_left_us', 1900)))
        right = int(hp.get('steer_right_us', self.hw_cfg.get('steer_right_us', 1100)))
        amp = self.args.steer_amp
        thr = abs(self.args.throttle)
        try:
            for nm, s, exp_us, q in (('左', amp, c + amp * (left - c), '前輪は左に切れましたか'),
                                     ('右', -amp, c + amp * (right - c), '前輪は右に切れましたか'),
                                     ('中央', 0.0, c, '前輪はまっすぐですか')):
                self.hold('a_' + nm, s, 0.0, 1.0, f'ステア {nm} ({s:+.2f})')
                ans = self.ask(f'  {q}? [y/n] ')
                st = self.col.get('a_' + nm, 'status')
                pwm = [x['steer_pwm_us'] for x in st if x['steer_pwm_us']]
                pmsg = f'、PWM {pwm[-1]} us (期待 {exp_us:.0f})' if pwm else ''
                pwm_bad = bool(pwm) and abs(pwm[-1] - exp_us) > 15
                if ans == 'y' and not pwm_bad:
                    self.add(S, Result(f'ステア {nm}', OK, f'目視 OK{pmsg}'))
                else:
                    self.add(S, Result(f'ステア {nm}', NG, f'目視 {ans or "無回答"}{pmsg}',
                                       'PWM が期待と違うなら arduino_bridge が指令を受けていない。'
                                       '左右が逆なら hw_params.yaml の steer_left_us / steer_right_us を入れ替える。'
                                       '中央がずれるなら steer_center_us (docs/calibration.md 1.)'))
            self.hold('a_thr', 0.0, thr, 2.5, f'スロットル前進 {thr:.2f}')
            ans = self.ask('  車輪は前進の向きに回りましたか? [y/n] ')
            self.actuator.set(0.0, 0.0)
            st = self.col.get('a_thr', 'status')
            ws = [x['wheel_speed_mps'] for x in st]
            w = float(np.mean(ws[len(ws) // 2:])) if ws else 0.0
            if w > 0.05:
                self.add(S, Result('スロットル → 車輪速', OK, f'{w:.2f} m/s (前進指令で正)'))
            else:
                self.add(S, Result('スロットル → 車輪速', NG, f'{w:.2f} m/s',
                                   '車輪速が出ない: ESC がアームしていない (起動音)・中立の較正・RPM センサの配線・'
                                   'pulses_per_motor_rev。回っているのに 0 なら RPM センサ'))
            if ans == 'y':
                self.add(S, Result('前進の向き (目視)', OK, '前に回った'))
            else:
                self.add(S, Result('前進の向き (目視)', NG, f'目視 {ans or "無回答"}',
                                   'RPM センサは向きが分からず、arduino_bridge は指令の符号で前後を決めるので、車輪速では分からない。'
                                   '逆に回るなら FW の THROTTLE_REVERSED を反転して書き込み直す (ESC の設定を変えた後に多い)'))
            self.hold('a_stop', 0.0, 0.0, 2.0, 'ニュートラル')
            st = self.col.get('a_stop', 'status')
            ws = [abs(x['wheel_speed_mps']) for x in st]
            w = float(ws[-1]) if ws else 0.0
            self.add(S, Result('ニュートラルで止まるか', OK if w < 0.05 else WARN, f'2 秒後 {w:.2f} m/s',
                               '' if w < 0.05 else 'ニュートラルで回り続ける = throttle_neutral_us の較正'))
        finally:
            self.actuator.stop()

    # ---------------------------------------------------------------
    def report(self):
        print('')
        order = []
        for r in self.results:
            if r.section not in order:
                order.append(r.section)
        self.results.sort(key=lambda r: order.index(r.section))     # 安定ソート: 節の中の順は保つ
        sec = None
        for r in self.results:
            if r.section != sec:
                sec = r.section
                print(f'\n=== {sec} ===')
            print(f'  {r.level:<4} {r.name}: {r.msg}')
            if r.hint and r.level in (WARN, NG):
                print(f'         → {r.hint}')
            elif r.hint and r.level == SKIP:
                print(f'         ({r.hint})')
        n_ng = sum(1 for r in self.results if r.level == NG)
        n_w = sum(1 for r in self.results if r.level == WARN)
        n_ok = sum(1 for r in self.results if r.level == OK)
        print('\n' + '=' * 60)
        if n_ng:
            print(f'判定: ★NG {n_ng} 件 / 注意 {n_w} 件 / OK {n_ok} 件 — ★NG を直すこと')
            for r in self.results:
                if r.level == NG:
                    print(f'  ★ [{r.section}] {r.name}: {r.msg}')
        elif n_w:
            print(f'判定: 注意 {n_w} 件 / OK {n_ok} 件 — 走れるが注意の項目を見ておく')
        else:
            print(f'判定: すべて OK ({n_ok} 件)')
        return 1 if n_ng else 0

    def shutdown(self):
        try:
            if self.actuator is not None:
                self.actuator.stop()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.exec.shutdown(timeout_sec=1.0)
            self.th.join(timeout=1.0)
            self.node.destroy_node()
            self.rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass


def main(argv=None):
    ap = argparse.ArgumentParser(description='起動後のハードウェア点検 (車は静止させて実行)')
    ap.add_argument('--duration', type=float, default=15.0, help='静止点検の秒数 (ヨーのドリフトは 60 が確実)')
    ap.add_argument('--no-lidar', action='store_true', help='LiDAR を積まない構成')
    ap.add_argument('--no-camera', action='store_true', help='カメラを見ない')
    ap.add_argument('--heading-deg', type=float, default=None,
                    help='車を置いた向き (コースの x 軸から左回り [度])。地磁気の方位と mag_declination_deg を見る')
    ap.add_argument('--mag-turn', action='store_true', help='手で左に回して地磁気とジャイロの向きを比べる')
    ap.add_argument('--turn-s', type=float, default=12.0, help='--mag-turn の測定秒数')
    ap.add_argument('--motor-test', action='store_true', help='★車輪を浮かせて★ モーター電流で地磁気が乱れないか')
    ap.add_argument('--motor-throttle', type=float, default=0.15, help='--motor-test のスロットル (0〜0.3)')
    ap.add_argument('--actuators', action='store_true', help='★車輪を浮かせて★ ステア左右・スロットルを確認')
    ap.add_argument('--steer-amp', type=float, default=0.8, help='--actuators のステアの大きさ (0〜1)')
    ap.add_argument('--throttle', type=float, default=0.15, help='--actuators のスロットル (0〜0.3)')
    args = ap.parse_args(argv)
    args.motor_throttle = min(0.3, abs(args.motor_throttle))
    args.throttle = min(0.3, abs(args.throttle))
    args.steer_amp = min(1.0, abs(args.steer_amp))

    def on_term(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)

    print(f'hw_live_check: ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "(未設定=0)")}')
    lc = LiveCheck(args)
    code = 1
    try:
        lc.discover()
        lc.static_phase()
        lc.judge_static()
        if args.mag_turn:
            lc.mag_turn()
        if args.motor_test:
            lc.motor_test()
        if args.actuators:
            lc.actuators()
        code = lc.report()
    except KeyboardInterrupt:
        print('\n中断 (ニュートラルを送って終わる)')
        code = 2
    finally:
        lc.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
