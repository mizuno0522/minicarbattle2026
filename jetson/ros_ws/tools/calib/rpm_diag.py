#!/usr/bin/env python3
"""車輪速 (RPM) センサの誤検出を仮説ごとに切り分ける (ROS 不要)。

Nano に arduino/rpm_diag/rpm_diag.ino を書き込んでから使う。arduino_bridge は止めておく。

  記録:  python3 rpm_diag.py run --port /dev/ttyUSB0 --out rpm_diag_1.csv
  解析:  python3 rpm_diag.py analyze rpm_diag_1.csv [--no-hall]

★ 前輪を床から浮かせて台に載せること (タイヤが空転する試験がある)。
  押さえる・押す試験は画面の指示が出たときだけ手を出す。止めたいときは Ctrl-C (Nano は 0.5 秒で中立に戻る)。

試験 (段) と、見る仮説:
  still      ESC 入・中立・車輪は止めたまま        H2 停止中の雑音 (10/10 に毎秒 9〜16 の誤パルス)
  esc_off    ESC の電源だけ切る (任意)             H2 の出どころが ESC/モーター線か、それ以外 (LiDAR の昇圧・配線) か
  drive_xx   空転で一定スロットル 0.06〜0.35       H1 PWM の切り替えを拾う / H4 量子化 / 定速での倍率
  coast      駆動を抜いて惰行                       H3 逆起電力が小さいとパルスが出ない (惰行中にパルスが出ない疑い)
  brake      回してからブレーキ                     H3 ブレーキ中 (相が短絡) にパルスが出ない
  stall_xx   前輪を手で押さえて弱いスロットル      H1 止まっているのに通電で数える (10/10 人工芝で 0.16 m/s 相当)
  push       ESC 中立のまま車輪を手で回す          H3 駆動なしの低速で数えられるか

ホール (モーターのセンサーケーブルを分岐して A1/A2/A3) があれば、それを「真の回転」として比べる。
2 極モーター (15.5T) はホール 6 遷移で 1 回転。RPM センサは 1 回転 1 パルス (hw_params.yaml)。
"""
import argparse
import math
import statistics as st
import sys
import threading
import time

M_PER_MOTOR_REV = math.pi * 0.0572 / 5.8  # 0.0310 m (hw_params.yaml の tire_diameter_m / gear_ratio_total)
PPR = 1.0                                   # RPM センサのパルス/モーター 1 回転
HALL_PER_REV = 6                            # 2 極・ホール 3 個
VALID_HALL = {1, 2, 3, 4, 5, 6}


def thr_us(frac):
    return int(round(1500 + 400 * frac))


# --------------------------------------------------------------------- run
def run(args):
    import serial  # pyserial
    ser = serial.Serial(args.port, 500000, timeout=0.05)
    time.sleep(2.0)  # Nano のリセット待ち
    ser.reset_input_buffer()
    out = open(args.out, 'w')
    seg = ['boot']
    stop = threading.Event()

    def reader():
        rest = b''
        while not stop.is_set():
            data = ser.read(4096)
            if not data:
                continue
            rest += data
            *lines, rest = rest.split(b'\n')
            for ln in lines:
                s = ln.decode(errors='replace').strip()
                if s:
                    out.write(f'{seg[0]},{s}\n')

    th = threading.Thread(target=reader, daemon=True)
    th.start()

    def hold(name, frac, sec):
        seg[0] = name
        t_end = time.time() + sec
        while time.time() < t_end:
            ser.write(f'T{thr_us(frac)}\n'.encode())
            time.sleep(0.1)
        print(f'  {name}: {sec:.0f} s (スロットル {frac:+.2f})', flush=True)

    def ask(msg):
        seg[0] = 'wait'
        r = input(f'\n>> {msg}\n   [Enter で開始 / s で飛ばす] ').strip().lower()
        return r != 's'

    try:
        print('前輪を浮かせ、ESC の電源を入れて中立 (ビープが止まる) を確かめてください。')
        if ask('車輪が止まっていることを確認'):
            hold('still', 0.0, 8)
        if ask('ESC の電源 (走行用電池) だけ切る。Nano・Jetson・LiDAR は入れたまま'):
            hold('esc_off', 0.0, 8)
            input('>> ESC の電源を入れ直し、ビープが止まったら Enter ')
            hold('rearm', 0.0, 3)
        if ask('空転の試験 (前輪が浮いていること)'):
            for f in args.steps:
                hold(f'drive_{int(round(f * 100)):02d}', f, 3)
            hold('coast', 0.0, 5)
            hold('spinup', 0.25, 2)
            hold('brake', -0.5, 2)
            hold('settle', 0.0, 2)
        if ask('前輪を手でしっかり押さえ、押さえたまま Enter (弱いスロットルを 2 秒ずつ)'):
            for f in (0.06, 0.10):
                hold(f'stall_{int(round(f * 100)):02d}', f, 2)
            hold('settle', 0.0, 1)
        if ask('ESC は中立のまま。Enter の後 8 秒、前輪をゆっくり手で回す (前・後・速さを変えて)'):
            hold('push', 0.0, 8)
    except KeyboardInterrupt:
        print('\n中断')
    finally:
        seg[0] = 'end'
        ser.write(b'T1500\n')
        time.sleep(0.3)
        stop.set()
        th.join(timeout=1)
        out.close()
        ser.close()
    print(f'記録: {args.out}\n解析: python3 {sys.argv[0]} analyze {args.out}')


# ----------------------------------------------------------------- analyze
def pct(xs, p):
    if not xs:
        return float('nan')
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p / 100 * len(xs)))]


def load(path):
    segs = {}
    order = []
    for ln in open(path):
        parts = ln.strip().split(',')
        if len(parts) < 3 or parts[1] not in ('R', 'H', 'S'):
            continue
        name, kind = parts[0], parts[1]
        if name in ('wait', 'boot', 'end'):
            continue
        if name not in segs:
            segs[name] = {'R': [], 'H': [], 'S': []}
            order.append(name)
        segs[name][kind].append([int(x) for x in parts[2:]])
    return segs, order


def unwrap(ts):
    out, off, prev = [], 0, None
    for t in ts:
        if prev is not None and t < prev - 2**31:
            off += 2**32
        out.append(t + off)
        prev = t
    return out


def seg_stats(d, use_hall):
    S = d['S']
    if len(S) < 2:
        return None
    ts = unwrap([s[0] for s in S])
    dur = (ts[-1] - ts[0]) / 1e6
    drops = S[-1][2] - S[0][2]
    r = d['R']
    rt = unwrap([e[0] for e in r])
    rises = [t for t, e in zip(rt, r) if e[1] == 1]
    widths = []  # High の幅 (立ち上がり → 立ち下がり) [us]
    last_rise = None
    for t, e in zip(rt, r):
        if e[1] == 1:
            last_rise = t
        elif last_rise is not None:
            widths.append(t - last_rise)
            last_rise = None
    iv = [b - a for a, b in zip(rises, rises[1:])]
    res = dict(dur=dur, drops=drops, rises=len(rises), rate=len(rises) / dur if dur else 0,
               iv_med=pct(iv, 50), iv_min=min(iv) if iv else float('nan'),
               short=sum(1 for x in iv if x < 5000), w_med=pct(widths, 50), w_p5=pct(widths, 5))
    res['rev_rpm'] = len(rises) / PPR
    if use_hall:
        h = d['H']
        trans = [e for e in h if e[1] in VALID_HALL]
        res['hall_bad'] = sum(1 for e in h if e[1] not in VALID_HALL)
        res['rev_hall'] = len(trans) / HALL_PER_REV
        res['ratio'] = res['rev_rpm'] / res['rev_hall'] if res['rev_hall'] >= 1 else float('nan')
    # H4: 50 ms の窓で数えた速度のばらつき (一定スロットルの段で意味がある)
    if dur > 1.0 and len(rises) > 5:
        t0 = ts[0]
        nwin = int(dur / 0.05)
        cnt = [0] * nwin
        for t in rises:
            k = int((t - t0) / 50000)
            if 0 <= k < nwin:
                cnt[k] += 1
        v = [c * M_PER_MOTOR_REV / PPR / 0.05 for c in cnt[nwin // 3:]]  # 立ち上がりを除く後ろ 2/3
        vi = [M_PER_MOTOR_REV / PPR / (x / 1e6) for x in iv[len(iv) // 3:] if x > 0]
        if len(v) > 3 and len(vi) > 3:
            res['v_win_mean'], res['v_win_sd'] = st.mean(v), st.pstdev(v)
            res['v_iv_med'], res['v_iv_sd'] = st.median(vi), (pct(vi, 75) - pct(vi, 25)) / 1.349  # 外れ値に強い幅
    return res


def analyze(args):
    segs, order = load(args.log)
    use_hall = not args.no_hall and any(segs[n]['H'] for n in order)
    rows = {}
    print(f'{"段":10s} {"秒":>5s} {"パルス/s":>8s} {"RPM回転":>7s} '
          + (f'{"ホール回転":>9s} {"比":>5s} ' if use_hall else '')
          + f'{"間隔<5ms":>8s} {"幅中央us":>8s} {"落とし":>6s}')
    for n in order:
        r = seg_stats(segs[n], use_hall)
        if not r:
            continue
        rows[n] = r
        print(f'{n:10s} {r["dur"]:5.1f} {r["rate"]:8.1f} {r["rev_rpm"]:7.1f} '
              + (f'{r["rev_hall"]:9.1f} {r["ratio"]:5.2f} ' if use_hall else '')
              + f'{r["short"]:8d} {r["w_med"]:8.0f} {r["drops"]:6d}')

    print('\n--- 判定 ---')

    def g(n, k, default=float('nan')):
        return rows.get(n, {}).get(k, default)

    # H2
    still, off = g('still', 'rate'), g('esc_off', 'rate')
    print(f'H2 停止中の雑音: 中立 {still:.1f} /s、ESC 電源断 {off:.1f} /s → ', end='')
    if not still > 0.5:
        print('停止中の誤パルスは出ていない (10/10 と条件が違う。会場の床・LiDAR の昇圧・電池の電圧を疑う)')
    elif off == off and off < 0.2 * still:
        print('ESC/モーター線から来ている (ESC の電源を切ると消える) → H1 と同じ根。ホールに替えるか、相電圧の検出をやめる')
    elif off == off:
        print('ESC を切っても残る → 配線の誘導・GND・プルアップの弱さ (外付け 4.7 kΩ・シュミット・ツイスト線で比べる)')
    else:
        print('esc_off を取っていないので出どころは未確定')
    # H1
    for n in ('stall_06', 'stall_10'):
        if n in rows:
            hr = f'、ホール {rows[n]["rev_hall"]:.1f} 回転' if use_hall else ''
            v = rows[n]['rate'] * M_PER_MOTOR_REV / PPR
            print(f'H1 {n}: 押さえて通電 {rows[n]["rate"]:.1f} パルス/s (= {v:.2f} m/s 相当){hr} → '
                  + ('通電だけで数える (相の PWM を拾っている)' if rows[n]['rate'] > 1 else '止めていれば数えない'))
    # 定速
    drv = [n for n in order if n.startswith('drive_')]
    if drv and use_hall:
        rs = ', '.join(f'{n[6:]}:{rows[n]["ratio"]:.2f}' for n in drv if n in rows)
        print(f'定速の倍率 (RPM/ホール、1.00 が正): {rs}  ← 低いスロットルほど 1 より大きければ H1')
    elif drv:
        rs = ', '.join(f'{n[6:]}:{rows[n]["short"]}' for n in drv if n in rows)
        print(f'定速で 5 ms 未満の間隔 (あり得ない短さ) の数: {rs}  ← 多ければ PWM を拾っている (H1)')
    # H3
    for n in ('coast', 'brake', 'push'):
        if n in rows:
            if use_hall:
                print(f'H3 {n}: RPM {rows[n]["rev_rpm"]:.1f} 回転 / ホール {rows[n]["rev_hall"]:.1f} 回転 → '
                      + ('取りこぼしあり' if rows[n]['ratio'] < 0.9 else '数えている'))
            else:
                print(f'H3 {n}: RPM {rows[n]["rev_rpm"]:.1f} 回転 (ホールなし: 目と耳の回転と比べる)')
    # H4
    for n in drv:
        r = rows.get(n, {})
        if 'v_win_sd' in r:
            print(f'H4 {n}: 50 ms 窓の速度 {r["v_win_mean"]:.2f}±{r["v_win_sd"]:.2f} m/s、'
                  f'パルス間隔からの速度 {r["v_iv_med"]:.2f}±{r["v_iv_sd"]:.2f} m/s')
    if any(r['drops'] for r in rows.values()):
        print('★ 落とし (drops) あり: 記録が追いつかないほど速いエッジ = 数 kHz の雑音 (PWM) が入っている')
    if use_hall and any(r.get('hall_bad', 0) for r in rows.values()):
        print('★ ホールの不正状態 (000/111) あり: 分岐配線・GND を確認')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('run')
    a.add_argument('--port', default='/dev/ttyUSB0')
    a.add_argument('--out', default='rpm_diag.csv')
    a.add_argument('--steps', type=float, nargs='+', default=[0.06, 0.10, 0.15, 0.25, 0.35])
    b = sub.add_parser('analyze')
    b.add_argument('log')
    b.add_argument('--no-hall', action='store_true')
    args = ap.parse_args()
    run(args) if args.cmd == 'run' else analyze(args)


if __name__ == '__main__':
    main()
