#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""IMU (MPU-9250) の静止での確認。手順書 3. 「IMU バイアス確認」をスクリプトにしたもの。

静止で数十秒記録して、次を出す:
  - ジャイロ: 残りのバイアス (mpu9250_node が起動時に推定して引いた後の値)・ノイズ・ヨーのドリフト
  - 加速度: 静止時のノルム (accel_calib.py の 6 面較正が効いているか)
  - 取付の傾き: 水平に置いたときの重力の向きから roll / pitch のずれ (IMU が上下逆・横倒しでないかも)
  - mpu9250_node の静止判定 (/imu/is_still) が成り立っているか。成り立たないとバイアス推定が永久に走らない

ジャイロのバイアスは mpu9250_node が起動のたびに静止区間から推定し (gyro_bias_samples=400、静止中は
ゆっくり追従)、yaml には持たない。なのでここで書く値は無い (確認だけ)。静止判定の閾値
(localization.yaml の still_gyro_sd / still_accel_sd) が実測のノイズに対して狭すぎるときだけ、--write で広げる。

使い方:
  python3 imu_calib.py                 # 30 秒静止で測る (mpu9250_node が起動していること)
  python3 imu_calib.py --recalib       # 先に /imu/recalibrate でバイアスを取り直させてから測る
  python3 imu_calib.py --duration 60 --write
"""

import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc           # noqa: E402
import calib_math as cm             # noqa: E402

GRAVITY = 9.80665


def analyze(imu, still, yaw, loc, accel_calibrated):
    """imu: [t, gx, gy, gz, ax, ay, az]。戻り値 (結果 dict, 警告のリスト, 書く値 dict)。"""
    res, warns, upd = {}, [], {}
    t = imu[:, 0]
    g = imu[:, 1:4]
    a = imu[:, 4:7]
    dur = float(t[-1] - t[0])
    res['rate_hz'] = (len(t) - 1) / dur if dur > 0 else float('nan')
    res['gyro_mean'] = g.mean(axis=0).tolist()
    res['gyro_sd'] = g.std(axis=0).tolist()
    gz_mean = float(g[:, 2].mean())
    res['yaw_drift_deg_per_min_gyro'] = math.degrees(gz_mean) * 60.0
    if yaw is not None and len(yaw) > 10:
        res['yaw_drift_deg_per_min_filter'] = math.degrees(cm.drift_rate(yaw[:, 0], yaw[:, 1])) * 60.0
    am = a.mean(axis=0)
    nrm = np.linalg.norm(a, axis=1)
    res['accel_mean'] = am.tolist()
    res['accel_norm'] = float(nrm.mean())
    res['accel_norm_sd'] = float(nrm.std())
    res['tilt_roll_deg'], res['tilt_pitch_deg'] = cm.tilt_from_accel(am)
    if still is not None and len(still):
        res['still_frac'] = float(np.mean(still[:, 1] > 0.5))

    # --- 向き (z が上か) ---
    ax_main = int(np.argmax(np.abs(am)))
    if ax_main != 2 or am[2] < 0:
        nm = ['x', 'y', 'z'][ax_main]
        sg = '+' if am[ax_main] > 0 else '-'
        warns.append(f"重力が {sg}{nm} 軸に出ている (水平に置いたなら +z のはず)。IMU が"
                     f"{'上下逆' if ax_main == 2 else '横倒し'}に付いている。/imu/yaw_rate の符号・前後の軸"
                     " (fusion.yaml の imu_forward_axis) がずれ、ヨーの向きが逆になる。取付を直すのが先。")
    # --- ジャイロ ---
    gsd_th = float(loc.get('still_gyro_sd', 0.010))
    asd_th = float(loc.get('still_accel_sd', 0.150))
    gsd = float(np.max(g.std(axis=0)))
    if abs(gz_mean) > 0.003:
        warns.append(f"ジャイロ z の残りのバイアス {gz_mean:+.4f} rad/s "
                     f"(= {math.degrees(gz_mean) * 60:+.1f} 度/分)。mpu9250_node のバイアス推定が"
                     " 終わっていない・ずれている。静止させて /imu/recalibrate (--recalib) を。")
    drift_min = abs(res['yaw_drift_deg_per_min_gyro'])
    if drift_min > math.degrees(0.05):
        warns.append(f"ヨーのドリフト {drift_min:.1f} 度/分 (手順書の目安 0.05 rad = 2.9 度/分 以内)。")
    if gsd > 0.7 * gsd_th:
        new = round(min(0.02, max(gsd_th, 2.0 * gsd)), 4)
        warns.append(f"ジャイロのノイズ {gsd:.4f} rad/s が静止判定の閾値 still_gyro_sd {gsd_th} に近い。"
                     f" 静止判定が落ちやすい → {new} に広げる (--write。上限 0.02: 広げすぎると低速の旋回を"
                     "静止と取り違える)。振動源 (ファン・台) も確認。")
        if new > gsd_th:
            upd['still_gyro_sd'] = new
    if res['accel_norm_sd'] > 0.7 * asd_th:
        new = round(min(0.30, max(asd_th, 2.0 * res['accel_norm_sd'])), 3)
        warns.append(f"加速度ノルムのばらつき {res['accel_norm_sd']:.3f} が still_accel_sd {asd_th} に近い → {new}"
                     " (上限 0.30。実機の静止ノイズは 0.03 なので、これより大きいなら振動源を探す)")
        if new > asd_th:
            upd['still_accel_sd'] = new
    if 'still_frac' in res and res['still_frac'] < 0.5:
        warns.append(f"/imu/is_still が静止中なのに {res['still_frac'] * 100:.0f} % しか真にならない。"
                     " バイアス推定が進まない。上の閾値を見ること。")
    # --- 加速度 ---
    err = res['accel_norm'] - GRAVITY
    if abs(err) > 0.15:
        if not accel_calibrated:
            warns.append(f"加速度のノルム {res['accel_norm']:.3f} m/s^2 (g との差 {err:+.2f})。"
                         " accel_calib.yaml が既定値 = 6 面較正をしていない。実行すること:"
                         " python3 src/minicar_localization/scripts/accel_calib.py (mpu9250_node を止めて)")
        else:
            warns.append(f"加速度のノルム {res['accel_norm']:.3f} m/s^2 (差 {err:+.2f})。6 面較正が"
                         " 合っていない。accel_calib.py --verify で確かめ、ずれていればやり直す。")
    # --- 傾き ---
    tilt = math.hypot(res['tilt_roll_deg'], res['tilt_pitch_deg'])
    if ax_main == 2 and am[2] > 0 and tilt > 2.0:
        warns.append(
            f"取付の傾き roll {res['tilt_roll_deg']:+.1f} / pitch {res['tilt_pitch_deg']:+.1f} 度 (床が水平なら)。"
            f" 横加速度に {GRAVITY * math.sin(math.radians(res['tilt_roll_deg'])):+.2f} m/s^2、前後加速度に"
            f" {-GRAVITY * math.sin(math.radians(res['tilt_pitch_deg'])):+.2f} m/s^2 の重力が漏れ、/imu/pitch"
            " (坂道の検出) もずれる。取付を水平に直すのが確実。")
    return res, warns, upd


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--duration', type=float, default=30.0, help='静止で記録する時間 [s]')
    ap.add_argument('--recalib', action='store_true', help='先に /imu/recalibrate を送ってバイアスを取り直させる')
    ap.add_argument('--write', action='store_true', help='静止判定の閾値を広げる必要があれば localization.yaml に書く')
    args = ap.parse_args()

    cc.banner("IMU の静止確認")
    print("""
  用意: 車を水平な床 (水準器があれば確認) に置き、触らない。台・机の振動、ファンにも注意。
        mpu9250_node と imu_filter_node が起動していること (calibration.launch.py)。""")
    cc.wait_enter("  置いたら")
    from sensor_msgs.msg import Imu, Temperature
    from std_msgs.msg import Bool, Float32
    ros = cc.RosIO('imu_calib')
    rec = cc.Recorder(ros)
    rec.add('imu', '/imu/data_raw', Imu, lambda m: (
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
    rec.add('still', '/imu/is_still', Bool, lambda m: (1.0 if m.data else 0.0,))
    rec.add('yaw', '/imu/yaw', Float32, lambda m: (m.data,))
    rec.add('temp', '/imu/temp', Temperature, lambda m: (m.temperature,))
    try:
        miss = rec.wait(['imu'], timeout=5.0)
        if miss:
            cc.report_missing(miss, {'imu': ' mpu9250_node が起動しているか (I2C 0x68)。'})
            return 1
        if args.recalib:
            pub = ros.pub('/imu/recalibrate', Bool)
            time.sleep(0.5)
            m = Bool()
            m.data = True
            for _ in range(3):
                pub.publish(m)
                time.sleep(0.1)
            cc.info("/imu/recalibrate を送った。推定が終わるまで 8 秒待つ (静止のまま)...")
            time.sleep(8.0)
        rec.clear()
        t0 = time.monotonic()
        while time.monotonic() - t0 < args.duration:
            time.sleep(0.5)
            print(f"\r  記録中 {time.monotonic() - t0:4.0f}/{args.duration:.0f} s", end='', flush=True)
        print()
        imu = rec.array('imu')
        still = rec.array('still')
        yaw = rec.array('yaw')
        temp = rec.array('temp')
    finally:
        ros.close()

    if len(imu) < 50:
        cc.warn("IMU のデータが少なすぎます。")
        return 1
    loc = cc.get_yaml_params(cc.LOC_YAML, 'mpu9250_node')
    import yaml
    try:
        with open(cc.ACCEL_YAML) as f:
            ac = yaml.safe_load(f)
        accel_cal = not (np.allclose(ac['accel_scale'], 1) and np.allclose(ac['accel_bias'], 0))
    except Exception:       # noqa: BLE001
        accel_cal = False
    res, warns, upd = analyze(imu, still if len(still) else None, yaw if len(yaw) else None, loc, accel_cal)

    cc.banner("結果")
    cc.info(f"記録 {len(imu)} 点 ({res['rate_hz']:.0f} Hz)" +
            (f"、温度 {temp[:, 1].mean():.1f} ℃" if len(temp) else ''))
    gm, gs = res['gyro_mean'], res['gyro_sd']
    cc.info("ジャイロ 残りのバイアス [rad/s]: " + ' '.join(f"{v:+.5f}" for v in gm))
    cc.info("ジャイロ ノイズ sd     [rad/s]: " + ' '.join(f"{v:.5f}" for v in gs))
    cc.info(f"ヨーのドリフト: {res['yaw_drift_deg_per_min_gyro']:+.2f} 度/分 (ジャイロ z の平均から)"
            + (f" / {res['yaw_drift_deg_per_min_filter']:+.2f} 度/分 (/imu/yaw)"
               if 'yaw_drift_deg_per_min_filter' in res else ''))
    cc.info(f"加速度ノルム: {res['accel_norm']:.3f} m/s^2 (g = 9.807、差 {res['accel_norm'] - GRAVITY:+.3f})"
            f"  6 面較正: {'済' if accel_cal else '未 (既定値)'}")
    cc.info(f"取付の傾き: roll {res['tilt_roll_deg']:+.2f} 度 / pitch {res['tilt_pitch_deg']:+.2f} 度")
    if 'still_frac' in res:
        cc.info(f"/imu/is_still が真の割合: {res['still_frac'] * 100:.0f} %")
    else:
        cc.info("/imu/is_still が届かない (sim なら正常)")
    if warns:
        print()
        for w in warns:
            cc.warn(w)
    else:
        cc.info("問題なし。")
    cc.save_session('imu_calib', {**res, 'warnings': warns}, {'imu': imu})
    if upd:
        cc.update_yaml_keys(cc.LOC_YAML, upd, section='mpu9250_node', write=args.write)
        if args.write:
            cc.restart_note(['mpu9250_node'])
    else:
        cc.info("書き換える値なし (ジャイロのバイアスは mpu9250_node が起動ごとに推定する)。")
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main() or 0)
    except KeyboardInterrupt:
        print("\n  中断しました。")
        sys.exit(130)
