#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MPU-9250 加速度センサの 6 面較正ツール (対話式・ROS 不要)。

なぜ必要か:
  実機の加速度は静止しているのに **ノルムが 0.905g** しか出ない
  (2026-08-16 実測。±2/4/8/16g の全レンジで同じ値・ノイズ sd 0.003 なので
  レンジ設定ミスではなく素子の系統誤差)。このずれ 0.93m/s^2 は
  mpu9250_node の静止判定閾値 still_accel_threshold=0.35 を超えるため、
  **静止判定が永久に成立せず**ジャイロバイアス推定が走らない。

モデル:
  a_cal = scale * (a_raw - bias)      (軸ごとのスケールとバイアス、計 6 パラメータ)
  静止中はどの姿勢でも |a_cal| = g になる、という条件だけで解ける。
  軸間の傾き (misalignment) までは取らない。ミニカーの用途では
  スケール/バイアスが支配的で、6 姿勢を手で作る精度では
  非対角成分はノイズに埋もれるため。

車体に載せたままでなくてよい:
  測っているのは素子固有のスケール/バイアスなので、基板をケーブルで
  引き出して手で持ち替えるだけでも結果は同じ。地磁気のハードアイアンと違い
  周囲の磁気環境や車体構成に依存しない。

使い方:
  python3 accel_calib.py                 # 自動: 姿勢を検出して勝手に記録する
  python3 accel_calib.py --manual        # 対話式: 6 回 Enter を押す
  python3 accel_calib.py --verify        # 既存の較正値の検証だけ行う
"""

import argparse
import os
import struct
import sys
import time
from collections import deque

import numpy as np

try:
    import smbus2
except ImportError:
    sys.exit("smbus2 がありません: pip3 install smbus2")


REG_CONFIG = 0x1A
REG_GYRO_CONFIG = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_ACCEL_CONFIG2 = 0x1D
REG_SMPLRT_DIV = 0x19
REG_ACCEL_XOUT_H = 0x3B
REG_PWR_MGMT_1 = 0x6B
REG_WHO_AM_I = 0x75

GRAVITY = 9.80665

ACCEL_MAP = {2: (0x00, 16384.0), 4: (0x08, 8192.0),
             8: (0x10, 4096.0), 16: (0x18, 2048.0)}

# 6 姿勢。axis は「そのとき重力と逆向き (上) になる車体軸」。
# imu_link は x=前 / y=左 / z=上 なので、水平に置いた状態が +Z 上。
POSES = [
    ('+Z', 2, +1, '水平に置く (いつもの姿勢。天面が上)'),
    ('-Z', 2, -1, '上下ひっくり返す (天面が下)'),
    ('+X', 0, +1, '前を上に向けて立てる (鼻先が天井)'),
    ('-X', 0, -1, '後ろを上に向けて立てる (尻が天井)'),
    ('+Y', 1, +1, '左を上に向けて横倒し'),
    ('-Y', 1, -1, '右を上に向けて横倒し'),
]


def find_config_dir():
    """src/minicar_localization/config を cwd から上に向かって探す。

    較正値はリビルドで消えないようソースツリー側に書きたいが、
    このスクリプトは install/lib からも実行されうるので __file__ 基準にはしない。
    """
    d = os.path.abspath(os.getcwd())
    while True:
        cand = os.path.join(d, 'src', 'minicar_localization', 'config')
        if os.path.isdir(cand):
            return cand
        parent = os.path.dirname(d)
        if parent == d:
            return None
        d = parent


class Accel:
    """MPU-9250 の加速度読み出し。ジャンパ配線の接触不良に耐える。

    実測 (2026-08-16): 較正中にセンサを持ち替えていると
    `OSError: [Errno 121] Remote I/O error` が散発する。線が動くだけで
    NACK になるため、配線を直しても手で持ち替える以上は完全には消せない。
    1 回の失敗で較正全体を捨てるのは割に合わないので、
    「少し待って読み直す → だめならバスを掴み直す」まで自前でやる。
    """

    def __init__(self, bus_no, addr, accel_g, dlpf, retries=6):
        self.bus_no = bus_no
        self.addr = addr
        self.retries = max(1, retries)
        self.transient = 0        # 読み直しで回復した回数 (配線の健康度の目安)
        self.reopens = 0
        self.bus = None
        self._open()

        who = self._rd_byte(REG_WHO_AM_I)
        print(f"WHO_AM_I = 0x{who:02X}"
              f"{'  (MPU-9250)' if who == 0x71 else '  (MPU-6500)' if who == 0x70 else '  ★想定外'}")

        self._wr(REG_PWR_MGMT_1, 0x80)   # reset
        time.sleep(0.1)
        self._wr(REG_PWR_MGMT_1, 0x01)   # PLL
        time.sleep(0.01)
        self._wr(REG_CONFIG, dlpf & 0x07)
        self._wr(REG_ACCEL_CONFIG2, dlpf & 0x07)
        self._wr(REG_SMPLRT_DIV, 0x00)
        cfg, self.lsb = ACCEL_MAP[accel_g]
        self._wr(REG_ACCEL_CONFIG, cfg)
        time.sleep(0.05)

    # -- 低レベル: 失敗したら待って再試行、途中で一度バスを掴み直す --------
    def _open(self):
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception:       # noqa: BLE001
                pass
        self.bus = smbus2.SMBus(self.bus_no)

    def _retry(self, fn, what):
        last = None
        for attempt in range(self.retries):
            try:
                v = fn()
                if attempt:
                    self.transient += 1
                return v
            except OSError as e:
                last = e
                # 半分まで来ても直らないなら掴み直す (瞬断からの復帰用)
                if attempt == self.retries // 2:
                    try:
                        self._open()
                        self.reopens += 1
                    except OSError:
                        pass
                time.sleep(0.01 * (attempt + 1))
        raise IOError(
            f"I2C {what} が {self.retries} 回連続で失敗しました: {last}\n"
            f"  i2c-{self.bus_no} / 0x{self.addr:02X}。"
            f" ジャンパの緩み・抜けを疑ってください。") from last

    def _wr(self, reg, val):
        self._retry(lambda: self.bus.write_byte_data(self.addr, reg, val),
                    f"write 0x{reg:02X}")

    def _rd_byte(self, reg):
        return self._retry(lambda: self.bus.read_byte_data(self.addr, reg),
                           f"read 0x{reg:02X}")

    def read(self):
        """加速度を m/s^2 で返す (較正前の生値)。"""
        r = self._retry(
            lambda: self.bus.read_i2c_block_data(self.addr, REG_ACCEL_XOUT_H, 6),
            'block read 0x3B')
        v = struct.unpack('>3h', bytes(r))
        return np.array([x / self.lsb * GRAVITY for x in v])

    def health(self):
        """配線の健康度を 1 行で返す。"""
        if not self.transient and not self.reopens:
            return "I2C 読み出しエラーなし"
        return (f"★ I2C を {self.transient} 回読み直し / "
                f"{self.reopens} 回掴み直して復帰しました。"
                " 配線の接触を疑ってください")

    def collect(self, n, still_sd, timeout_s=30.0):
        """静止するまで待ってから n サンプル集めて平均を返す。

        「静止」は絶対値ではなく **ばらつき (標準偏差)** で判定する。
        バイアスやスケール誤差があっても正しく効くのはこちらだけ。
        """
        t0 = time.time()
        win = []
        while True:
            win.append(self.read())
            if len(win) > 50:
                win.pop(0)
            if len(win) == 50:
                sd = np.std(np.array(win), axis=0).max()
                if sd < still_sd:
                    break
                if time.time() - t0 > timeout_s:
                    print(f"    ! 静止しません (ばらつき {sd:.3f} > {still_sd}) → そのまま測ります")
                    break
            time.sleep(0.01)

        buf = []
        for _ in range(n):
            buf.append(self.read())
            time.sleep(0.005)
        return np.mean(np.array(buf), axis=0), np.std(np.array(buf), axis=0).max()


def auto_collect(dev, args):
    """姿勢を自動検出して 6 方向ぶん集める (Enter 不要)。

    静止していることは **ばらつき** で判定する。バイアスやスケール誤差が
    あっても正しく効くのはこれだけ (絶対値で見ると較正前は必ず落ちる)。
    静止したらその向きが ±X/±Y/±Z のどれに一番近いかで枠を埋める。
    枠が埋まっていれば無視するので、同じ向きに戻しても二重登録されない。
    """
    canon = [(n, a, s) for n, a, s, _ in POSES]
    got = {}
    win = deque(maxlen=args.window)
    t0 = time.time()
    last_note = 0.0

    print("センサをゆっくり持ち替えて、6 方向それぞれで 1〜2 秒静止させてください。")
    print("(机に置く/立てる/横に倒す。振り回すのではなく『止める』のが大事)")
    print(f"制限時間 {args.timeout:.0f} 秒。Ctrl-C で中断。\n", flush=True)

    while len(got) < 6:
        if time.time() - t0 > args.timeout:
            print(f"\n★ 制限時間切れ。{len(got)}/6 しか取れませんでした。", flush=True)
            return None
        win.append(dev.read())
        time.sleep(0.01)
        if len(win) < win.maxlen:
            continue

        arr = np.array(win)
        if np.std(arr, axis=0).max() > args.still_sd:
            continue                                    # まだ動いている

        v = arr.mean(axis=0)
        n = np.linalg.norm(v)
        if n < 1e-6:
            continue
        u = v / n
        # 一番近い正準方向の枠に入れる。斜めすぎるものは姿勢が曖昧なので捨てる
        # (最小二乗自体は斜めでも解けるが、6 方向に散っていないと解が縮退する)。
        name, axis, sign = max(canon, key=lambda c: u[c[1]] * c[2])
        if u[axis] * sign < args.min_cos:
            if time.time() - last_note > 3.0:
                last_note = time.time()
                print(f"  (静止しましたが向きが斜めです。もう少し軸に沿わせてください)",
                      flush=True)
            continue
        if name in got:
            continue

        got[name] = v
        remain = [c[0] for c in canon if c[0] not in got]
        print(f"  [{len(got)}/6] {name} 上を記録  {np.round(v, 4)}"
              f"  |a|={n:.4f}   残り: {' '.join(remain) if remain else 'なし'}",
              flush=True)
        win.clear()     # 次は持ち替えてから判定させる

    print("\n6 方向そろいました。", flush=True)
    return [(k, v, 0.0) for k, v in got.items()]


def solve(samples):
    """|scale*(a-bias)| = g を満たす scale/bias を最小二乗で求める。

    初期値は対向 2 姿勢の差/和から閉形式で出し、Gauss-Newton で全姿勢を使って詰める。
    姿勢の作り方が雑でも (手で立てるので必ず数度は傾く) 全姿勢を使う分そこそこ頑健。
    """
    meas = {k: v for k, v, _ in samples}

    scale = np.ones(3)
    bias = np.zeros(3)
    for ax, plus, minus in ((0, '+X', '-X'), (1, '+Y', '-Y'), (2, '+Z', '-Z')):
        if plus in meas and minus in meas:
            hi = meas[plus][ax]
            lo = meas[minus][ax]
            bias[ax] = (hi + lo) / 2.0
            span = (hi - lo) / 2.0
            if abs(span) > 1e-3:
                scale[ax] = GRAVITY / span

    A = np.array([v for _, v, _ in samples])          # (N,3) 生値
    for _ in range(50):
        c = scale * (A - bias)                        # (N,3) 補正後
        norm = np.linalg.norm(c, axis=1)              # (N,)
        res = norm - GRAVITY
        # ヤコビアン: d|c|/dscale_k = c_k*(a_k-bias_k)/|c| , d|c|/dbias_k = -scale_k*c_k/|c|
        J = np.hstack([c * (A - bias) / norm[:, None],
                       -scale * c / norm[:, None]])
        try:
            step, *_ = np.linalg.lstsq(J, -res, rcond=None)
        except np.linalg.LinAlgError:
            break
        scale = scale + step[0:3]
        bias = bias + step[3:6]
        if np.max(np.abs(step)) < 1e-9:
            break
    return scale, bias


def report(samples, scale, bias):
    print("\n  姿勢   補正前ノルム   補正後ノルム   誤差")
    print("  ----------------------------------------------")
    worst = 0.0
    for name, v, _ in samples:
        before = np.linalg.norm(v)
        after = np.linalg.norm(scale * (v - bias))
        err = after - GRAVITY
        worst = max(worst, abs(err))
        print(f"  {name:>3}   {before:8.4f}      {after:8.4f}    {err:+7.4f} m/s^2")
    print(f"\n  最大残差 {worst:.4f} m/s^2 "
          f"(still_accel_threshold=0.35 に対して {'十分小さい' if worst < 0.1 else '★大きい。姿勢を作り直して再測定を'})")
    return worst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bus', type=int, default=1, help='I2C バス番号 (既定 1 = 40ピン 27/28番)')
    ap.add_argument('--addr', type=lambda s: int(s, 0), default=0x68)
    ap.add_argument('--range', type=int, default=4, choices=[2, 4, 8, 16],
                    help='加速度レンジ [g]。localization.yaml の accel_range_g に合わせる')
    ap.add_argument('--dlpf', type=int, default=3)
    ap.add_argument('--samples', type=int, default=200, help='1 姿勢あたりの平均サンプル数')
    ap.add_argument('--still-sd', type=float, default=0.08,
                    help='静止とみなす標準偏差 [m/s^2]')
    ap.add_argument('--output', default=None, help='書き出し先 YAML')
    ap.add_argument('--verify', action='store_true',
                    help='測定せず、既存の accel_calib.yaml を今の姿勢で検証する')
    ap.add_argument('--manual', action='store_true',
                    help='自動検出をやめ、6 回 Enter を押す対話式にする')
    ap.add_argument('--window', type=int, default=100,
                    help='自動検出で静止を見る窓 [サンプル] (約 100 = 1 秒)')
    ap.add_argument('--min-cos', type=float, default=0.75,
                    help='自動検出で軸に沿っているとみなす cos (0.75 = 約41度まで)')
    ap.add_argument('--timeout', type=float, default=300.0,
                    help='自動検出の制限時間 [秒]')
    args = ap.parse_args()

    cfg_dir = find_config_dir()
    out = args.output or (os.path.join(cfg_dir, 'accel_calib.yaml') if cfg_dir else 'accel_calib.yaml')

    # 接続そのものが死んでいる場合も traceback ではなく理由を出す。
    try:
        dev = Accel(args.bus, args.addr, args.range, args.dlpf)
    except OSError as e:
        print(f"★ IMU に繋がりません: {e}")
        print(f"  確認: i2cdetect -y -r {args.bus} 0x60 0x70   (0x68 が見えるか)")
        return 1

    if args.verify:
        import yaml
        with open(out) as f:
            c = yaml.safe_load(f)
        scale = np.array(c['accel_scale'], dtype=float)
        bias = np.array(c['accel_bias'], dtype=float)
        v, sd = dev.collect(args.samples, args.still_sd)
        print(f"\n  生値       {np.round(v, 4)}  |a|={np.linalg.norm(v):.4f}")
        cal = scale * (v - bias)
        print(f"  補正後     {np.round(cal, 4)}  |a|={np.linalg.norm(cal):.4f}"
              f"  誤差 {np.linalg.norm(cal) - GRAVITY:+.4f} m/s^2")
        print(f"  {dev.health()}")
        return 0

    print("\n=== 加速度 6 面較正 ===")
    print("面が水平でなくても最小二乗で吸収するので、姿勢は神経質にならなくて可。\n")

    try:
        if args.manual:
            samples = []
            for name, axis, sign, hint in POSES:
                try:
                    input(f"[{len(samples) + 1}/6] {name} 上: {hint}  → Enter")
                except EOFError:
                    print("\n標準入力がありません。--manual を外して自動検出をお使いください。")
                    return 1
                v, sd = dev.collect(args.samples, args.still_sd)

                # 押し間違い / 向き違いを検出する。意図した軸が本当に上か。
                got = int(np.argmax(np.abs(v)))
                got_sign = 1 if v[got] > 0 else -1
                tag = 'xyz'[got]
                if got != axis or got_sign != sign:
                    print(f"    ★ 向きが違うようです: 実測では "
                          f"{'+' if got_sign > 0 else '-'}{tag.upper()} が上。"
                          f" そのまま記録しますが、姿勢を確認してください。")
                print(f"    {np.round(v, 4)}  |a|={np.linalg.norm(v):.4f} m/s^2"
                      f"  (ばらつき {sd:.3f})")
                samples.append((name, v, sd))
        else:
            samples = auto_collect(dev, args)
            if samples is None:
                return 1
    except KeyboardInterrupt:
        print("\n中断しました。")
        return 1
    except IOError as e:
        # リトライしても直らない = 本当に外れている。traceback ではなく
        # 何を確かめればよいかを出す。
        print(f"\n★ {e}")
        print("  ここまでの測定は破棄します (既存の較正値は変更していません)。")
        return 1

    scale, bias = solve(samples)

    print("\n=== 結果 ===")
    print(f"  {dev.health()}")
    print(f"  scale = {np.round(scale, 6).tolist()}")
    print(f"  bias  = {np.round(bias, 6).tolist()}  [m/s^2]")
    worst = report(samples, scale, bias)

    body = (
        "# MPU-9250 加速度較正値 (accel_calib.py が自動生成)\n"
        "#\n"
        "#   a_cal = accel_scale * (a_raw - accel_bias)      [m/s^2]\n"
        "#\n"
        "# 未較正だと静止時ノルムが 0.905g しか出ず、mpu9250_node の\n"
        "# still_accel_threshold=0.35 を超えて静止判定が永久に成立しない。\n"
        f"# 較正時の設定: bus={args.bus} addr=0x{args.addr:02X} "
        f"accel_range_g={args.range} samples={args.samples}\n"
        f"# 全姿勢での最大残差: {worst:.4f} m/s^2\n"
        "\n"
        f"accel_scale: [{scale[0]:.6f}, {scale[1]:.6f}, {scale[2]:.6f}]\n"
        f"accel_bias:  [{bias[0]:.6f}, {bias[1]:.6f}, {bias[2]:.6f}]\n"
    )
    with open(out, 'w') as f:
        f.write(body)
    print(f"\n  書き出し: {out}")
    print("  反映するには: colcon build --packages-select minicar_localization")
    return 0


if __name__ == '__main__':
    sys.exit(main())
