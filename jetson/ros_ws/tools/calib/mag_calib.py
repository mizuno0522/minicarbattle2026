#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""地磁気 (MPU-9250 内蔵 AK8963) の較正。sensor_fusion が向きの補正に地磁気を使う (fusion.yaml の
use_magnetometer: true) ので、mag_calib.yaml が既定値 (オフセット 0・単位行列) のままだと
車体の鉄・モーター・配線の分だけ向きがずれる。

サブコマンド (順にやる):
  fit      /imu/mag_raw を記録しながら車体を水平に 2 周 (できれば傾けて 8 の字も) 回す
           → hard-iron オフセットと soft-iron 行列 → mag_calib.yaml (--write)
             併せて水平磁場の強さ → fusion.yaml の mag_nominal_ut (--write)
  check    較正後の方位をジャイロと比べて確かめる (回しながら見る)
  motor    車輪を浮かせてスロットルを数段かけ、モーターの電流で地磁気がどれだけ乱れるかを測る
  heading  コースで、地図の向きが分かっている置き方 (例 0/90/180/270 度) で磁気の方位を測る
           → fusion.yaml の mag_declination_deg と mag_nominal_ut (--write)

前提: mpu9250_node が起動していること (ros2 launch minicar_bringup calibration.launch.py か
      ros2 launch minicar_localization localization.launch.py)。/imu/mag_raw は較正前の値なので、
      今の mag_calib.yaml が何であっても記録には影響しない。書き換えた後は mpu9250_node を再起動する
      (較正値は起動時に読む)。

単位と形 (mpu9250_node._publish_mag と同じ):
  /imu/mag_raw は [T]。mpu9250_node が mag_axis_remap (既定 'ak8963') で AK8963 の軸を加速度・ジャイロ
  (imu_link) の軸にそろえた後の値 (AK8963 は X/Y が入れ替わり Z が逆。データシートの通り)。
  /imu/mag = mag_softiron_matrix @ (raw - mag_offset)。offset は [T]、行列は無次元。いずれも そろえた後の軸。
  fit は方位の回る向きをジャイロと比べて、そろえ方が合っているかも確かめる (合わなければ mag_axis_remap を直す)。
  sensor_fusion は /imu/mag の x, y だけを使い、方位 = -atan2(y, x) + mag_declination_deg と置く。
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


# =====================================================================
# 記録
# =====================================================================
def start_ros(args, need_imu=True):
    from sensor_msgs.msg import MagneticField, Imu
    ros = cc.RosIO('mag_calib')
    rec = cc.Recorder(ros)
    rec.add('mag', args.topic, MagneticField,
            lambda m: (m.magnetic_field.x * 1e6, m.magnetic_field.y * 1e6, m.magnetic_field.z * 1e6))
    if need_imu:
        rec.add('imu', '/imu/data_raw', Imu,
                lambda m: (m.angular_velocity.z, m.linear_acceleration.x,
                           m.linear_acceleration.y, m.linear_acceleration.z))
    names = ['mag'] + (['imu'] if need_imu else [])
    miss = rec.wait(names, timeout=5.0)
    cc.report_missing(miss, {
        'mag': f" ({args.topic}) mpu9250_node が起動しているか、enable_magnetometer: true か、"
               "AK8963 の初期化に失敗していないか (ノードのログ) を確認。",
        'imu': " (/imu/data_raw) ジャイロが無いと軸の向きを自動で決められません。"})
    if 'mag' in miss:
        ros.close()
        sys.exit(1)
    return ros, rec, ('imu' not in miss) if need_imu else False


def load_current_cal():
    """今の mag_calib.yaml を MagCal で返す (既定値なら is_default=True)。"""
    import yaml
    with open(cc.MAG_YAML) as f:
        c = yaml.safe_load(f)
    off = np.array(c['mag_offset'], float) * 1e6
    S = np.array(c['mag_softiron_matrix'], float)
    is_def = np.allclose(off, 0) and np.allclose(S, np.eye(3))
    return cm.MagCal(off, S, 'yaml', 0.0), is_def


def node_remap():
    """mpu9250_node の mag_axis_remap (localization.yaml に無ければノードの既定 'ak8963')。"""
    return str(cc.get_yaml_params(cc.LOC_YAML, 'mpu9250_node').get('mag_axis_remap', 'ak8963'))


def accel_is_calibrated():
    import yaml
    try:
        with open(cc.ACCEL_YAML) as f:
            c = yaml.safe_load(f)
        return not (np.allclose(c['accel_scale'], 1.0) and np.allclose(c['accel_bias'], 0.0))
    except Exception:       # noqa: BLE001
        return False


# =====================================================================
# fit
# =====================================================================
def choose_axes(raw, model, t_mag, t_g, gz, bias, level_up):
    """/imu/mag_raw の軸がジャイロと合っているかを、方位の回る向きで決める。戻り値 (P, 名前, slope, 全候補)。

    'none' = そのまま (mpu9250_node の mag_axis_remap で既にそろっている、のが正常)
    'swap' = さらに (y, x, -z) に並べ替えると合う (= ノードの mag_axis_remap が実機と合っていない)
    """
    cands = []
    for name, P in (('none', cm.P_IDENT), ('swap', cm.P_AK8963)):
        try:
            cal, inf = cm.calibrate_mag(raw, model=model, P=P, level_up=level_up)
        except Exception as e:      # noqa: BLE001
            cands.append((name, P, float('nan'), None, str(e)))
            continue
        C = cal.apply(raw)
        h = cm.mag_heading(C[:, 0], C[:, 1])
        sl, rot = cm.gyro_slope(t_mag, h, t_g, gz, bias)
        cands.append((name, P, sl, cal, inf))
    ok = [c for c in cands if np.isfinite(c[2])]
    if not ok:
        return None, None, float('nan'), cands
    best = min(ok, key=lambda c: abs(c[2] - 1.0))
    return best[1], best[0], best[2], cands


def heading_residual(cal, raw, t_mag, t_g, gz, bias):
    """補正後の方位とジャイロ積分の食い違い (平均を除いた p95 と最大) [deg]。"""
    C = cal.apply(raw)
    h = np.unwrap(cm.mag_heading(C[:, 0], C[:, 1]))
    g = np.asarray(gz) - bias
    yaw = np.concatenate([[0.0], np.cumsum(0.5 * (g[1:] + g[:-1]) * np.diff(t_g))])
    ya = np.interp(t_mag, t_g, yaw)
    r = cm.wrap_pi(h - ya)
    r = cm.wrap_pi(r - cm.circ_mean(r))
    a = np.degrees(np.abs(r))
    return float(np.percentile(a, 95)), float(a.max())


def cmd_fit(args):
    cc.banner("地磁気の較正 (fit)")
    if args.from_file:
        d = np.load(args.from_file)
        mag, imu = d['mag'], d['imu'] if 'imu' in d.files else np.zeros((0, 5))
        still_t1 = float(d['still_t1']) if 'still_t1' in d.files else (mag[0, 0] if len(mag) else 0)
        have_imu = len(imu) > 10
        cc.info(f"読み込み: {args.from_file} (地磁気 {len(mag)} 点, IMU {len(imu)} 点)")
    else:
        print("""
  用意: 車を床 (鉄の少ない所。机の脚・鉄骨・スピーカー・ノート PC から 1 m 以上) に置く。
        電源はいつもどおり (バッテリー・ESC・Jetson を載せた走るときの構成で)。
  やること:
    1. 最初の 3 秒は触らずに置いておく (ジャイロのバイアスと水平を取る)。
    2. 床に置いたまま、車体をその場でゆっくり 2 周以上回す (1 周 10〜15 秒くらい)。
       → 水平の楕円 (ellipse)。走行の向きにはこれが効く。
    3. できれば続けて、持ち上げて傾けながら 8 の字に回す (前後左右・上下を一通り)。
       → 楕円体 (ellipsoid)。傾けたデータが十分あれば自動で 3D になる。
    Enter で記録を終える (最長 --duration 秒)。""")
        cc.wait_enter("  準備ができたら")
        ros, rec, have_imu = start_ros(args)
        try:
            rec.clear()
            t0 = time.monotonic()
            print("  静止 3 秒...", flush=True)
            time.sleep(3.0)
            still_t1 = time.monotonic()
            print("  回してください。Enter で終了。")
            last = 0
            while time.monotonic() - t0 < args.duration:
                if cc.enter_pressed():
                    break
                time.sleep(0.1)
                if time.monotonic() - last > 1.0:
                    last = time.monotonic()
                    m = rec.array('mag')
                    rot = 0.0
                    if have_imu:
                        im = rec.array('imu', t0=still_t1)
                        if len(im) > 2:
                            rot = abs(np.sum(np.diff(im[:, 0]) * im[1:, 1])) / (2 * math.pi)
                    xy = m[:, 1:3] - m[:, 1:3].mean(axis=0) if len(m) > 10 else np.zeros((0, 2))
                    cov = cm.heading_coverage(np.arctan2(xy[:, 1], xy[:, 0])) if len(xy) else 0
                    print(f"\r  {time.monotonic() - t0:5.1f}s  点 {len(m):5d}  "
                          f"回転 {rot:4.1f} 周 (ジャイロ)  方位の区画 {cov:2d}/12   ", end='', flush=True)
            print()
            mag = rec.array('mag')
            imu = rec.array('imu') if have_imu else np.zeros((0, 5))
        finally:
            ros.close()
        cc.save_session('mag_fit', {'topic': args.topic}, {'mag': mag, 'imu': imu, 'still_t1': still_t1})

    if len(mag) < 200:
        cc.warn(f"地磁気の点が {len(mag)} 点しかありません (200 点以上必要)。")
        return 1
    t_mag, raw = mag[:, 0], mag[:, 1:4]
    dur = t_mag[-1] - t_mag[0]
    hz = len(mag) / max(dur, 1e-6)
    cc.info(f"地磁気 {len(mag)} 点 / {dur:.1f} s ({hz:.0f} Hz)")
    if hz < 20:
        cc.warn("地磁気の更新が遅い (20 Hz 未満)。I2C の負荷・DRDY を確認。")
    nrm = np.linalg.norm(raw, axis=1)
    cc.info(f"生の大きさ: 中央値 {np.median(nrm):.1f} uT (日本の地磁気は全体で約 45〜50 uT、水平成分 約 30 uT)")

    # --- ジャイロ・静止区間 ---
    bias = 0.0
    level_up = None
    t_g = gz = None
    rot_turns = float('nan')
    if have_imu:
        st = imu[imu[:, 0] <= still_t1]
        mv = imu[imu[:, 0] > still_t1]
        if len(st) > 50:
            bias = float(np.mean(st[:, 1]))
            acc = np.mean(st[:, 2:5], axis=0)
            sd = float(np.max(np.std(st[:, 1:2], axis=0)))
            if sd > 0.02 or abs(bias) > 0.02:
                # /imu/data_raw は mpu9250_node がバイアスを引いた後なので、残りは小さいはず
                cc.warn("最初の 3 秒に動いていたようです (ジャイロが静止でない)。バイアスと水平出しは使いません。")
                bias = 0.0
            elif accel_is_calibrated() and abs(np.linalg.norm(acc) - GRAVITY) < 0.5:
                level_up = acc / np.linalg.norm(acc)
            else:
                cc.info("加速度が未較正 (accel_calib.yaml が既定値) なので、3D のときの水平出しには使いません。")
        t_g, gz = imu[:, 0], imu[:, 1]
        if len(mv) > 2:
            rot_turns = abs(np.sum(np.diff(mv[:, 0]) * (mv[1:, 1] - bias))) / (2 * math.pi)

    # --- 軸の対応 ---
    model = args.model
    if args.axes == 'auto':
        if have_imu:
            P, axes_name, slope, cands = choose_axes(raw, model, t_mag, t_g, gz, bias, level_up)
            for name, _, sl, _, _ in cands:
                cc.info(f"  軸の候補 {name:8s}: 方位/ジャイロの傾き {sl:+.2f}")
            if P is None:
                cc.warn("回転が足りず軸の向きを確かめられません。そのまま (none) として進めます。")
                P, axes_name = cm.P_IDENT, 'none'
            elif abs(slope - 1.0) > 0.2:
                cc.warn(f"どの候補もジャイロと合いません (最良 {slope:+.2f})。回し方 (水平に・ゆっくり) か、"
                        "IMU の向き (z が上か: imu_calib.py) を確認。")
        else:
            P, axes_name = cm.P_IDENT, 'none'
            cc.warn("ジャイロが無いので軸はそのまま (none) と仮定します。heading で 2 方向以上測ると確かめられます。")
    else:
        axes_name = args.axes
        P = cm.P_AK8963 if args.axes == 'swap' else cm.P_IDENT
    remap = node_remap()
    if axes_name == 'swap':
        cc.warn(f"/imu/mag_raw の方位がジャイロと逆に回る。mpu9250_node の mag_axis_remap (今 '{remap}') が"
                " 実機と合っていない。localization.yaml の mpu9250_node に mag_axis_remap: "
                f"'{'none' if remap == 'ak8963' else 'ak8963'}' を入れてノードを再起動し、fit をやり直すこと"
                " (このまま書くなら --force。並べ替えを行列に畳み込むが、後で remap を直すと二重になる)。")

    try:
        cal, inf = cm.calibrate_mag(raw, model=model, P=P, level_up=level_up)
    except Exception as e:      # noqa: BLE001
        cc.warn(f"フィットに失敗: {e}。円 (circle) で求め直します。")
        cal, inf = cm.calibrate_mag(raw, model='circle', P=P)
    model = inf['model']

    # --- 分布の確認 ---
    C = cal.apply(raw)
    hd = np.arctan2(C[:, 1], C[:, 0])
    cov = cm.heading_coverage(hd)
    elev = np.degrees(np.arctan2(C[:, 2], np.hypot(C[:, 0], C[:, 1])))
    q, mean_mag = cm.mag_quality(raw, cal)
    q_raw = cm.raw_spread(raw - np.mean(raw, axis=0))
    cc.banner("結果")
    cc.info(f"モデル: {model}  (主成分の厚み比 {inf['flat_ratio']:.2f}。0.25 未満なら水平だけ = ellipse)")
    cc.info(f"軸: {axes_name}  ({'mpu9250_node のそろえ方 (mag_axis_remap) で合っている' if axes_name == 'none' else '★合っていない'})")
    cc.info(f"方位の区画: {cov}/12   回転: {rot_turns:.1f} 周 (ジャイロ)")
    if model == 'ellipsoid':
        cc.info(f"傾きの幅 (仰角): {elev.min():.0f} 〜 {elev.max():.0f} 度")
    cc.info(f"補正後の大きさ: 平均 {mean_mag:.1f} uT、ばらつき {q:.2f} % (補正前の目安 {q_raw:.1f} %)")
    if 'level_tilt_deg' in inf:
        cc.info(f"水平出し: {inf['level_tilt_deg']:.1f} 度回した "
                f"({'回した面の法線' if model in ('ellipse', 'circle') else '静止時の重力'}から)")
    warns = 0
    if cov < 11:
        cc.warn(f"方位が {cov}/12 区画しか埋まっていません。水平にもう 1 周、全方位を回してください。")
        warns += 1
    if np.isfinite(rot_turns) and rot_turns < 1.5:
        cc.warn(f"回転が {rot_turns:.1f} 周。2 周以上回すとばらつきが減ります。")
        warns += 1
    if model == 'ellipsoid' and np.ptp(elev) < 60:
        cc.warn("傾け方が足りないので 3D の行列の上下方向は当てになりません (--model ellipse を推奨)。")
        warns += 1
    if q > 5.0:
        cc.warn(f"補正後のばらつき {q:.1f} % が大きい (目安 2 % 以下)。近くの鉄・回している途中の"
                "ケーブルの動き・速すぎる回転を疑う。")
        warns += 1
    if not (15.0 < mean_mag < 90.0):
        cc.warn(f"磁場の大きさ {mean_mag:.1f} uT が地磁気として不自然。近くに磁石・鉄が無いか。")
        warns += 1
    if have_imu and t_g is not None:
        p95, mx = heading_residual(cal, raw, t_mag, t_g, gz, bias)
        cc.info(f"方位とジャイロの食い違い: p95 {p95:.1f} 度 / 最大 {mx:.1f} 度 (平均を除く。目安 p95 < 5 度)")
        if p95 > 10:
            cc.warn("方位がジャイロと 10 度以上食い違う。較正しても向きの補正に使えない状態。"
                    " 周りの鉄 (床下の鉄筋も) を避けて、もう一度。")
            warns += 1

    # 水平の強さ = fusion の mag_nominal_ut
    if model in ('ellipse', 'circle'):
        h_nom = float(np.mean(np.hypot(C[:, 0], C[:, 1])))
    else:
        st_mask = t_mag <= still_t1
        Cs = C[st_mask] if st_mask.sum() > 10 else C
        h_nom = float(np.median(np.hypot(Cs[:, 0], Cs[:, 1])))
        if level_up is None:
            cc.warn("3D で水平出しが無いので、水平成分の強さは参考値。heading で測り直すこと。")
    cc.info(f"水平磁場の強さ: {h_nom:.1f} uT  → fusion.yaml mag_nominal_ut "
            f"(今 {cc.get_yaml_params(cc.FUSION_YAML, 'sensor_fusion').get('mag_nominal_ut')})")

    off_t = cal.offset_ut * 1e-6
    print("\n  mag_offset [T]:", np.array2string(off_t, precision=9))
    print("  mag_softiron_matrix:\n", np.array2string(cal.S, precision=5))

    text = mag_yaml_text(cal, model, f"{axes_name} (mag_axis_remap: {remap})", q, cov, rot_turns, mean_mag, h_nom, inf)
    if axes_name == 'swap':
        warns += 1
    if warns and args.write and not args.force:
        cc.warn(f"警告が {warns} 件あるので書き込みません。取り直すか、承知の上なら --force。")
        args.write = False
    cc.write_with_backup(cc.MAG_YAML, text, dry_run=not args.write)
    if args.write:
        cc.update_yaml_keys(cc.FUSION_YAML, {'mag_nominal_ut': round(h_nom, 1)},
                            section='sensor_fusion', write=True)
        cc.restart_note(['mpu9250_node', 'sensor_fusion'])
        print("  次: mag_calib.py check (回して方位がジャイロと合うか) → motor → コースで heading")
    return 0


def mag_yaml_text(cal, model, axes, q, cov, turns, mean_mag, h_nom, inf):
    import datetime
    off = cal.offset_ut * 1e-6
    S = cal.S
    rows = '\n'.join('  - [' + ', '.join(f"{v:.6f}" for v in r) + ']' for r in S)
    return f"""# AK8963 地磁気センサ較正値 (tools/calib/mag_calib.py fit が生成)
#
#   /imu/mag = mag_softiron_matrix @ (/imu/mag_raw - mag_offset)     [T]
#
# 生成: {datetime.datetime.now().strftime('%Y-%m-%d %H:%M')}
# モデル: {model}   軸: {axes}
#   offset と行列は mpu9250_node が mag_axis_remap でそろえた後の軸 (/imu/mag_raw) に対する値。
#   mag_axis_remap を変えたら取り直すこと。
# 方位の区画 {cov}/12、回転 {turns:.1f} 周、補正後の大きさ {mean_mag:.1f} uT (ばらつき {q:.2f} %)
# 水平磁場 {h_nom:.1f} uT (fusion.yaml の mag_nominal_ut)
# 水平出し {inf.get('level_tilt_deg', 0.0):.1f} 度
{'# ellipse/circle (水平だけ) のときは鉛直成分を求めていないので z は 0 付近になる (sensor_fusion は x, y だけを使う)' if model in ('ellipse', 'circle') else '#'}
# 場所 (床の鉄筋・机) や車体の構成 (バッテリー・配線の取り回し) が変わったら取り直すこと。

mag_offset: [{off[0]:.9f}, {off[1]:.9f}, {off[2]:.9f}]
mag_softiron_matrix:
{rows}
"""


# =====================================================================
# check
# =====================================================================
def cmd_check(args):
    cc.banner("地磁気の確認 (check)")
    cal, is_def = load_current_cal()
    if is_def:
        cc.warn("mag_calib.yaml が既定値のままです。先に fit を。")
    print("  /imu/mag_raw に今の mag_calib.yaml を当てて方位を出し、ジャイロと比べる。")
    print("  床に置いたまま、ゆっくり 1〜2 周回す。Enter で終了。")
    cc.wait_enter("  準備ができたら")
    ros, rec, have_imu = start_ros(args)
    try:
        rec.clear()
        time.sleep(2.0)
        t_still = time.monotonic()
        t0 = time.monotonic()
        last = 0
        while time.monotonic() - t0 < args.duration:
            if cc.enter_pressed():
                break
            time.sleep(0.1)
            if time.monotonic() - last > 0.5:
                last = time.monotonic()
                m = rec.last('mag')
                if m is None:
                    continue
                c = cal.apply(np.array([m[1:4]]))[0]
                h = math.degrees(cm.mag_heading(c[0], c[1]))
                print(f"\r  方位 {h:7.1f} 度  |B水平| {math.hypot(c[0], c[1]):5.1f} uT  "
                      f"|B| {np.linalg.norm(c):5.1f} uT   ", end='', flush=True)
        print()
        mag, imu = rec.array('mag'), rec.array('imu') if have_imu else None
    finally:
        ros.close()
    if not have_imu or len(mag) < 100:
        return 0
    st = imu[imu[:, 0] <= t_still]
    bias = float(np.mean(st[:, 1])) if len(st) > 20 else 0.0
    if abs(bias) > 0.02:
        bias = 0.0          # 最初の 2 秒に動いていた
    C = cal.apply(mag[:, 1:4])
    h = cm.mag_heading(C[:, 0], C[:, 1])
    sl, rot = cm.gyro_slope(mag[:, 0], h, imu[:, 0], imu[:, 1], bias)
    q, mm = cm.mag_quality(mag[:, 1:4], cm.MagCal(cal.offset_ut, cal.S, 'ellipse', 0))
    cc.info(f"回転 {math.degrees(rot):.0f} 度  方位/ジャイロの傾き {sl:+.2f} (+1 が正常、-1 なら鏡像)")
    cc.info(f"|B水平| 平均 {mm:.1f} uT ばらつき {q:.1f} %")
    if np.isfinite(sl):
        p95, mx = heading_residual(cal, mag[:, 1:4], mag[:, 0], imu[:, 0], imu[:, 1], bias)
        cc.info(f"方位とジャイロの食い違い p95 {p95:.1f} 度 / 最大 {mx:.1f} 度")
        if sl < 0:
            cc.warn("方位の回り方がジャイロと逆。sensor_fusion は地磁気で向きを壊す。fit を --axes auto で取り直す。")
    return 0


# =====================================================================
# motor
# =====================================================================
def cmd_motor(args):
    cc.banner("モーター・サーボの電流による地磁気の乱れ (motor)")
    cal, is_def = load_current_cal()
    if is_def:
        cc.warn("mag_calib.yaml が既定値なので生の値で比べます (変化量 uT は較正前でも意味がある)。")
    print("""
  車体を台に載せて駆動輪を浮かせ、スロットルを数段かけたとき・舵を切ったときの地磁気の変化を測る。
  車体は動かさないこと (向きが変わると地磁気も変わる)。""")
    if not cc.confirm_wheels_lifted(args.yes_lifted):
        return 1
    steps = [float(s) for s in args.steps.split(',')]
    args.max_throttle = min(args.max_throttle, max(steps) + 1e-6)
    ros, rec, have_imu = start_ros(args, need_imu=False)
    act = cc.make_actuator(args, ros)
    rows = []
    try:
        act.neutral()
        time.sleep(2.0)

        def seg(label, settle, dur):
            time.sleep(settle)
            t0 = time.monotonic()
            time.sleep(dur)
            m = rec.array('mag', t0=t0)
            sp = act.wheel_speed(window=dur)
            B = cal.apply(m[:, 1:4]) if len(m) else np.zeros((0, 3))
            return label, B, sp

        base = seg('ニュートラル', 0.0, 3.0)
        rows.append(base)
        for s in steps:
            act.set_norm(steer=0.0, thr=s)
            rows.append(seg(f"スロットル {s:+.2f}", 1.0, 3.0))
            act.neutral()
            time.sleep(1.5)
        if not args.no_steer:
            for s in (1.0, -1.0):
                act.set_norm(steer=s, thr=0.0)
                rows.append(seg(f"ステア {s:+.0f} (保持)", 0.8, 2.0))
            act.neutral()
        rows.append(seg('ニュートラル (後)', 1.5, 3.0))
    except KeyboardInterrupt:
        print("\n  中断")
    finally:
        act.close()
        ros.close()

    if len(rows) < 2:
        return 1
    _, B0, _ = rows[0]
    bh = float(np.hypot(*np.mean(B0, axis=0)[:2])) if len(B0) else float('nan')
    cc.banner("結果")
    print(f"  {'条件':18s} {'車輪速':>8s} {'|dB|':>7s} {'|dB水平|':>9s} {'方位の変化':>10s}")
    worst = 0.0
    out = []
    for label, B, sp in rows:
        if len(B) < 5 or len(B0) < 5:
            print(f"  {label:18s} データなし")
            continue
        d, dh, dhead = cm.disturbance(B0, B)
        worst = max(worst, abs(dhead))
        out.append({'label': label, 'speed': sp, 'dB_ut': d, 'dBh_ut': dh, 'dheading_deg': dhead})
        print(f"  {label:18s} {sp:7.2f}  {d:6.2f}uT {dh:7.2f}uT {dhead:+9.1f}度")
    print(f"\n  水平磁場 {bh:.1f} uT に対して、最大の方位の変化 {worst:.1f} 度")
    if worst > 15:
        cc.warn("乱れが大きい (15 度超)。このままでは地磁気が向きを壊す。")
    elif worst > 5:
        cc.warn("乱れがやや大きい (5 度超)。")
    if worst > 5:
        print("""  手がかり:
    - IMU をモーター・ESC・バッテリーの太い配線から離す (距離の 3 乗で効く。2 倍離すと 1/8)。
    - モーターとバッテリーの電源線をより合わせる (行きと帰りの電流の磁場を打ち消す)。
    - 直せない間は fusion.yaml の use_magnetometer: false (ジャイロ + スキャンマッチで向きを持つ)、
      または mag_sigma_deg を大きく / mag_max_innovation_deg を小さくして弱く使う。
    - 浮かせた空転は走行より電流が小さい。走ると乱れはこれより大きい。""")
    else:
        print("  乱れは小さい。ただし浮かせた空転は走行 (加速時) より電流が小さいことに注意。")
    cc.save_session('mag_motor', {'rows': out, 'bh_ut': bh, 'worst_deg': worst})
    return 0


# =====================================================================
# heading
# =====================================================================
def cmd_heading(args):
    cc.banner("コースの向きと磁気の方位の対応 (heading)")
    cal, is_def = load_current_cal()
    if is_def:
        cc.warn("mag_calib.yaml が既定値です。先に fit をしないと偏角が向きごとにばらつきます。")
    yaws = [float(v) for v in args.yaw_deg.split(',')]
    print(f"""
  地図 (course.py) の座標: x 軸 = スタートの直線の向き (スタートの外壁 y=0 に平行、進行方向が +x)、
  ヨーは左回りが正。0 度 = スタートの直線を進行方向に向けて、壁に平行に置く。
  90 度 = そこから左へ直角、180 度 = 逆向き。床にテープで直角を作ると楽。
  測る向き: {yaws} 度 (--yaw-deg で変える)。2 つ以上測ると軸の向き (鏡像) も確かめられる。
  鉄骨・支柱から離れた、走路の中ほどで測ること (sensor_fusion が実際に使う場所の磁場で決める)。""")
    ros, rec, _ = start_ros(args, need_imu=False)
    bx, by, bh, used = [], [], [], []
    try:
        for y in yaws:
            cc.wait_enter(f"\n  車を {y:+.0f} 度に向けて置いたら")
            rec.clear()
            time.sleep(args.hold)
            m = rec.array('mag')
            if len(m) < 10:
                cc.warn("データなし")
                continue
            C = cal.apply(m[:, 1:4])
            mx, my = float(np.mean(C[:, 0])), float(np.mean(C[:, 1]))
            sd = math.degrees(cm.circ_std(np.arctan2(C[:, 1], C[:, 0])))
            bx.append(mx)
            by.append(my)
            bh.append(math.hypot(mx, my))
            used.append(math.radians(y))
            print(f"  {y:+6.0f} 度: 磁気の方位 atan2(by,bx) = {math.degrees(math.atan2(my, mx)):+7.1f} 度"
                  f"  |B水平| {math.hypot(mx, my):5.1f} uT  ゆれ {sd:.1f} 度")
    except KeyboardInterrupt:
        print("\n  中断")
    finally:
        ros.close()
    if not used:
        return 1
    r = cm.declination_from_poses(used, bx, by)
    nom = float(np.mean(bh))
    cc.banner("結果")
    cc.info("各姿勢の偏角: " + ', '.join(f"{v:+.1f}" for v in r['per_pose_deg']) + " 度")
    cc.info(f"mag_declination_deg = {r['decl_deg']:+.1f}  (食い違い最大 {r['spread_deg']:.1f} 度)")
    cc.info(f"mag_nominal_ut      = {nom:.1f}  (姿勢ごと {', '.join(f'{v:.1f}' for v in bh)})")
    ok = True
    if np.isfinite(r['slope']) and r['slope'] < 0:
        cc.warn("向きを変えたとき磁気の方位が逆に回った (鏡像)。fit を --axes auto でやり直すこと。")
        ok = False
    if r['spread_deg'] > 10:
        cc.warn(f"姿勢による食い違いが {r['spread_deg']:.0f} 度。較正がこの場所に合っていない "
                "(床の鉄・近くの構造物) か、置いた向きが不正確。fit をこの場所でやり直すとよい。")
    if len(bh) > 1 and (max(bh) - min(bh)) / nom > 0.15:
        cc.warn("向きで水平磁場の強さが 15 % 以上変わる (soft-iron の残り / 局所の擾乱)。")
    tol = float(cc.get_yaml_params(cc.FUSION_YAML, 'sensor_fusion').get('mag_magnitude_tol', 0.45))
    cc.info(f"(sensor_fusion は |B水平| が mag_nominal_ut の ±{tol * 100:.0f} % を外れた更新を捨てる)")
    cc.save_session('mag_heading', {'yaws_deg': yaws, 'bx': bx, 'by': by, **r, 'nominal_ut': nom})
    if not ok and args.write and not args.force:
        cc.warn("鏡像のまま偏角を書いても向きは合わないので書き込みません (--force で強行)。")
        args.write = False
    cc.update_yaml_keys(cc.FUSION_YAML, {'mag_declination_deg': round(r['decl_deg'], 1),
                                         'mag_nominal_ut': round(nom, 1)},
                        section='sensor_fusion', write=args.write)
    if args.write:
        cc.restart_note(['sensor_fusion'])
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd')
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--topic', default='/imu/mag_raw',
                        help='地磁気のトピック (既定 /imu/mag_raw。sim で試すなら /imu/mag)')
    common.add_argument('--write', action='store_true', help='yaml を書き換える (.bak を残す)')
    common.add_argument('--force', action='store_true', help='警告があっても書き込む')

    f = sub.add_parser('fit', parents=[common], help='楕円体/楕円フィット → mag_calib.yaml')
    f.add_argument('--duration', type=float, default=120.0, help='記録の最長 [s]')
    f.add_argument('--model', default='auto', choices=['auto', 'ellipsoid', 'ellipse', 'sphere', 'circle'])
    f.add_argument('--axes', default='auto', choices=['auto', 'none', 'swap'],
                   help='/imu/mag_raw の軸の扱い (auto = ジャイロと比べて決める。none = そのまま)')
    f.add_argument('--from-file', help='保存した記録 (.npz) から解き直す')

    c = sub.add_parser('check', parents=[common], help='較正後の方位をジャイロと比べる')
    c.add_argument('--duration', type=float, default=90.0)

    m = sub.add_parser('motor', parents=[common], help='モーター電流による乱れを測る (車輪を浮かせる)')
    m.add_argument('--steps', default='0.10,0.15,0.20', help='かけるスロットル (throttle_norm)')
    m.add_argument('--no-steer', action='store_true', help='ステアの試験を省く')
    m.add_argument('--yes-lifted', action='store_true', help=argparse.SUPPRESS)
    cc.add_actuator_args(m, max_thr=0.25, max_time=60.0)

    h = sub.add_parser('heading', parents=[common], help='地図の向きと磁気の方位 → mag_declination_deg')
    h.add_argument('--yaw-deg', default='0,90,180,270', help='置く向き (地図のヨー [deg]) のカンマ区切り')
    h.add_argument('--hold', type=float, default=3.0, help='1 姿勢の記録時間 [s]')

    args = ap.parse_args()
    if args.cmd is None:
        ap.print_help()
        return 1
    try:
        return {'fit': cmd_fit, 'check': cmd_check, 'motor': cmd_motor, 'heading': cmd_heading}[args.cmd](args)
    except KeyboardInterrupt:
        print("\n  中断しました。")
        return 130


if __name__ == '__main__':
    sys.exit(main() or 0)
