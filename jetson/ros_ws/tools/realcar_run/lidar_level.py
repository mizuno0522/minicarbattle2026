#!/usr/bin/env python3
"""LiDAR の水平合わせ (台の傾きを直しながら見る水準器)。車は動かさない。ROS は不要 (SCIP 直結)。
  ★ROS の urg_node が動いている間は使えない (LiDAR の接続は 1 本)。standby/arm の前にやる。
置き方: 平らな床で、前と左右に 5 m 以上なにも無い所 (前に物があると、その方向は測れない)。
原理: 走査面が床へ傾いていると、方向 φ の光線は r(φ) = h / (p·cosφ + q·sinφ) で床に当たる
  (p = 前下がり, q = 左下がり [rad], h = LiDAR の高さ)。床に当たった点から p, q を当てはめる。
  水平か上向きだと床に当たらない → 「床なし」。上向きは床では分からないので、
  ★目標は「ほんの少しだけ前下がりで、床が前・左右とも遠く (8 m 以上) に均等に見える」こと。
usage: lidar_level.py [--h 0.08] [--once] [--n 8]
"""
import argparse, math, socket, sys, time
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('--h', type=float, default=0.08, help='LiDAR の走査面の床からの高さ [m]')
ap.add_argument('--once', action='store_true', help='1 回だけ測って終わる')
ap.add_argument('--n', type=int, default=16, help='1 回の測定に使うスキャン数 (中央値)')
ap.add_argument('--rock', action='store_true',
                help='★推奨: 最初の 2 秒は触らない → 合図で 6 秒、車体の前を軽く押す・離すをくり返す。'
                     '揺らすと距離が大きく変わる光線だけを床とみなす (まっすぐな壁を床と取り違えない)')
ap.add_argument('--still-s', type=float, default=10.0)
ap.add_argument('--rock-s', type=float, default=20.0)
ap.add_argument('--ramp', nargs=3, type=float, metavar=('D1', 'D2', 'HT'),
                help='坂の方式 (広い床が無いとき): まっすぐな板を車の前に向けて置き、手前の端を床 (LiDAR 中心から水平 D1 m)、'
                     '奥の端を箱などに載せる (水平 D2 m・高さ HT m)。光線が板に当たる距離から、その距離での光線の高さを出す')
ap.add_argument('--dir', type=float, default=0.0, help='坂を置いた向き [deg] (+ = 左)。0 で前下がり、±45 で左右も分かる')
ap.add_argument('--front', action='store_true',
                help='細い廊下用: 正面 ±6 度だけを見て前下がりを出す (左右は出さない)。車を廊下の奥へまっすぐ向けて置く')
ap.add_argument('--png', default='', help='床とみなした点の図を書き出す (確認用)')
ap.add_argument('--ros', nargs='?', const='/scan_raw', default='',
                help='走行スタック (arm 済み) の LaserScan を読む (既定 /scan_raw = 床フィルタの前)。スタックを止めずに使える')
ap.add_argument('--fov', type=float, default=95.0, help='使う角度 ±deg (車体の写り込みを避ける)')
A = ap.parse_args()
H = A.h
WALL_LO, WALL_HI = 0.030, 0.120          # コースの壁: 床から 30〜120 mm (予選の資料)

if A.ros:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init(); _node = rclpy.create_node('lidar_level'); _q = []
    _node.create_subscription(LaserScan, A.ros, lambda m: _q.append(m), qos_profile_sensor_data)

    class _S:
        def sendall(self, b): pass
        def close(self): pass
    s = _S()
    _ANG0 = np.radians((np.arange(2161) - 1080) / 8.0)

    def scan():
        t0 = time.monotonic()
        while not _q:
            rclpy.spin_once(_node, timeout_sec=0.05)
            if time.monotonic() - t0 > 5:
                sys.exit(f'★ {A.ros} が来ない (arm 済みか、ROS_DOMAIN_ID は car_env.sh を source したか)')
        m = _q.pop(0); del _q[:-3]
        r = np.asarray(m.ranges, float)
        r[~np.isfinite(r)] = 0.0
        a = m.angle_min + m.angle_increment * np.arange(r.size)
        if r.size == 2161 and abs(a[0] - _ANG0[0]) < 1e-3:
            return r
        i = np.clip(np.round((_ANG0 - m.angle_min) / m.angle_increment).astype(int), 0, r.size - 1)
        out = r[i]; out[(_ANG0 < a[0] - 1e-3) | (_ANG0 > a[-1] + 1e-3)] = 0.0
        return out
else:
    s = socket.create_connection(('192.168.0.10', 10940), timeout=3)
    s.sendall(b'QT\n'); time.sleep(0.2)
    s.settimeout(0.3)
    try:                       # 前の接続の残り (連続送信の途中など) を捨てる
        while s.recv(65536):
            pass
    except Exception:          # noqa: BLE001
        pass
    s.settimeout(3)
    f = s.makefile('rb')


    def rd():
        out = []
        while True:
            l = f.readline()
            if l in (b'\n', b''):
                break
            out.append(l.rstrip(b'\n'))
        return out


    s.sendall(b'BM\n'); rd(); time.sleep(0.3)
    s.sendall(b'MD0000216001000\n'); rd()          # 連続 (00 = 無限)


    def scan():
        while True:
            L = rd()
            if len(L) < 4:
                continue
            data = b''.join(l[:-1] for l in L[3:])
            v = np.frombuffer(data, np.uint8).astype(np.int32) - 0x30
            n3 = v.size // 3 * 3
            v = v[:n3].reshape(-1, 3)
            d = (v[:, 0] << 12) | (v[:, 1] << 6) | v[:, 2]
            if d.size == 2161:
                return d / 1000.0



ANG = np.radians((np.arange(2161) - 1080) / 8.0)        # + = 左


def fit(r, only=None):
    """床の点に p, q を当てはめる。返り値 (p, q, 床の点のマスク) か None。only: 床の候補の光線"""
    k = np.isfinite(r) & (r > 0.4) & (r < 25) & (np.abs(ANG) < math.radians(A.fov))
    if only is not None:
        k &= only
    if k.sum() < 40:
        return None
    phi, rr = ANG[k], r[k]
    X = np.c_[np.cos(phi), np.sin(phi)]
    y = H / rr                                  # = p cosφ + q sinφ (床の点なら)
    rng = np.random.default_rng(0)
    best, bp = 0, None
    for _ in range(300):
        i, j = rng.choice(rr.size, 2, replace=False)
        if abs(phi[i] - phi[j]) < math.radians(15):
            continue
        try:
            pq = np.linalg.solve(X[[i, j]], y[[i, j]])
        except np.linalg.LinAlgError:
            continue
        m = X @ pq
        if np.any(m[[i, j]] <= 0):
            continue
        with np.errstate(divide='ignore'):
            rm = np.where(m > 1e-4, H / m, np.inf)
        inl = np.abs(rr - rm) < 0.04 + 0.03 * rr      # 遠いほど床の点は振れる
        # 床の点は角度に沿って連続に並ぶ → 広い角度にわたっていることを要求
        if inl.sum() > best and np.ptp(phi[inl]) > math.radians(40):
            best, bp = inl.sum(), inl
    if bp is None or best < 60:
        return None
    pq, *_ = np.linalg.lstsq(X[bp], y[bp], rcond=None)
    mask = np.zeros(r.size, bool); mask[np.flatnonzero(k)[bp]] = True
    return pq[0], pq[1], mask


def hit(p, q, deg):
    t = p * math.cos(math.radians(deg)) + q * math.sin(math.radians(deg))
    return H / t if t > 1e-5 else math.inf


def fmt(x):
    return '  なし ' if not math.isfinite(x) or x > 99 else f'{x:5.1f}m'


HIST = []


def save_png(R, mask, p, q):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    x, y = R * np.cos(ANG), R * np.sin(ANG)
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(-y, x, '.', ms=2, c='0.6', label='scan')
    if mask is not None:
        ax.plot(-y[mask], x[mask], '.', ms=3, c='r', label='floor pts')
        ph = np.radians(np.linspace(-A.fov, A.fov, 400)); rr = np.array([hit(p, q, math.degrees(v)) for v in ph])
        ok = rr < 30; ax.plot(-(rr * np.sin(ph))[ok], (rr * np.cos(ph))[ok], 'b-', lw=0.8, label='fitted floor line')
    ax.plot(0, 0, 'k^'); ax.set_aspect('equal'); ax.set_xlim(-8, 8); ax.set_ylim(-2, 14); ax.grid(alpha=.3)
    ax.set_xlabel('right [m]'); ax.set_ylabel('forward [m]'); ax.legend(loc='upper right')
    fig.savefig(A.png, dpi=90); plt.close(fig)


print(f'LiDAR の高さ h={H:.3f} m・壁 {WALL_LO*1000:.0f}〜{WALL_HI*1000:.0f} mm で計算。Ctrl-C で終了')
def report(R, res):
    if res is None:
        print('床なし: 揺らしても床に当たる光線が少ない (ほぼ水平か上向き)。上向きの疑いがあれば前を少し下げてもう一度')
        return
    p, q, m = res
    pd, qd = math.degrees(p), math.degrees(q)
    fl = {d: hit(p, q, d) for d in (90, 45, 0, -45, -90)}
    dn = (H - WALL_LO) / p if p > 1e-5 else math.inf
    up = (WALL_HI - H) / -p if p < -1e-5 else math.inf
    print(f'前下がり {pd:+.2f} 度  左下がり {qd:+.2f} 度  (床の点 {int(m.sum())})')
    print(f'静止で床に当たる: 左 {fmt(fl[90])} 左前 {fmt(fl[45])} 正面 {fmt(fl[0])} 右前 {fmt(fl[-45])} 右 {fmt(fl[-90])}')
    print(f'正面で壁の下 (30 mm) をくぐる {fmt(dn)}' + (f' / 上 (120 mm) を越える {fmt(up)}' if math.isfinite(up) else ''))
    adv = []
    if abs(pd) > 0.15: adv.append(f'前を {abs(pd):.2f} 度{"上げる" if pd > 0 else "下げる"}')
    if abs(qd) > 0.15: adv.append(f'{"左" if qd > 0 else "右"}を {abs(qd):.2f} 度上げる')
    print('→ ' + ('・'.join(adv) if adv else 'OK (±0.15 度以内)'))


if A.front:
    k = np.abs(ANG) < math.radians(6.0)
    print('正面 ±6 度。床をかすめる光線は距離が揺れて欠けやすい (揺れ 4 cm 超 か 欠け 20% 超 を床らしいとする)。Ctrl-C で終了')
    try:
        while True:
            S = np.array([scan() for _ in range(max(A.n, 40))])[:, k]; S[(S < 0.03) | (S > 60)] = np.nan
            with np.errstate(all='ignore'):
                med = np.nanmedian(S, 0); wid = np.nanpercentile(S, 90, 0) - np.nanpercentile(S, 10, 0)
                gone = np.isnan(S).mean(0)
            ok = np.isfinite(med)
            fl = ok & ((wid > 0.04) | (gone > 0.2))
            r = float(np.nanmedian(med)) if ok.any() else float('nan')
            if fl.sum() >= 0.5 * ok.sum() and ok.any():
                rf = float(np.nanmedian(med[fl]))
                print(f'{time.strftime("%H:%M:%S")}  床らしい ({int(fl.sum())}/{int(ok.sum())} 本, 揺れ {np.nanmedian(wid[fl]) * 100:.0f} cm, 欠け {gone[fl].mean() * 100:.0f}%)  '
                      f'正面 {rf:.2f} m → 前下がり {math.degrees(math.atan(H / rf)):+.2f} 度'
                      f'{"  → OK" if H / rf < math.tan(math.radians(0.35)) else f"  → 前を {math.degrees(math.atan(H / rf)) - 0.2:.2f} 度上げる"}')
            else:
                print(f'{time.strftime("%H:%M:%S")}  正面 {r:.2f} m は壁らしい (揺れ {np.nanmedian(wid[ok]) * 100 if ok.any() else 0:.0f} cm)  '
                      f'→ そこまで床に当たっていない = 前下がりは {math.degrees(math.atan(H / r)) if r > 0 else 0:.2f} 度未満 (上向きは分からない)')
            sys.stdout.flush()
            if A.once:
                break
    except KeyboardInterrupt:
        pass
    s.sendall(b'QT\n'); s.close(); sys.exit(0)

if A.ramp:
    D1, D2, HT = A.ramp
    k = np.abs(ANG - math.radians(A.dir)) < math.radians(2.0)
    hist = []
    print(f'坂: 手前 {D1:.3f} m (床)・奥 {D2:.3f} m (高さ {HT * 1000:.0f} mm)・向き {A.dir:+.0f} 度。Ctrl-C で終了')
    try:
        while True:
            S = np.array([scan() for _ in range(A.n)])[:, k]
            v = S[(S > D1 - 0.05) & (S < D2 + 0.05)]
            if v.size < A.n * 3:
                print(f'{time.strftime("%H:%M:%S")}  板に当たっていない (向き {A.dir:+.0f} 度の ±2 度で {D1:.2f}〜{D2:.2f} m の点 {v.size})'
                      + ('  → 光線が板より上: 奥をもっと高く' if v.size == 0 else ''))
            else:
                r = float(np.median(v)) * math.cos(math.radians(2.0) * 0)     # 向きの中心では水平距離 ≈ 距離
                z = HT * (r - D1) / (D2 - D1)
                ang = math.degrees(math.atan2(H - z, r))
                hist.append((r, z)); hist = hist[-200:]
                msg = (f'{time.strftime("%H:%M:%S")}  板に当たる距離 {r:.3f} m (点 {v.size})  そこでの光線の高さ {z * 1000:5.1f} mm  '
                       f'→ この向きの下がり {ang:+.2f} 度 (LiDAR 高さ {H * 1000:.0f} mm として)')
                print(msg)
            sys.stdout.flush()
            if A.once:
                break
    except KeyboardInterrupt:
        pass
    s.sendall(b'QT\n'); s.close(); sys.exit(0)

if A.rock:
    # 揺れを待つ: 大きな揺れ (前方の中央値が 20 cm 超動く) を見たあと、3 秒静かになったら終わる。最長 120 秒
    print('測定中: 好きなときに 5〜10 秒、車体を押す・離すをくり返し、そのあと手を離して 3 秒以上触らない (最長 120 秒)'); sys.stdout.flush()
    fr = np.abs(ANG) < math.radians(60); W = 120
    allk, fm, rocked, t0 = [], [], False, time.monotonic()
    while time.monotonic() - t0 < 120:
        d = scan(); allk.append(d)
        z = d[fr]; z = z[(z > 0.03) & (z < 60)]
        fm.append(np.median(z) if z.size else np.nan)
        if len(fm) >= 40:
            ref = np.nanmedian(fm[:40]) if not rocked else None
            if not rocked and np.nanmax(np.abs(np.array(fm[-40:]) - np.nanmedian(fm[-200:-40] if len(fm) > 200 else fm[:40]))) > 0.2:
                rocked = True; print(f'  揺れを検知 ({len(fm) / 40:.0f} 秒)'); sys.stdout.flush()
            if rocked and len(fm) >= W and np.nanmax(fm[-W:]) - np.nanmin(fm[-W:]) < 0.03:
                break
    allk = np.array(allk)
    print(f'録り終わり ({len(allk) / 40:.0f} 秒)' + ('' if rocked else '  ★揺れを検知できなかった')); sys.stdout.flush()
    Z = allk.astype(float); Z[(Z < 0.03) | (Z > 60)] = np.nan
    with np.errstate(all='ignore'):
        dev = [np.nanmedian(np.abs(np.nanmedian(Z[i:i + W], 0) - Z[i:i + W])[:, fr]) for i in range(0, len(Z) - W + 1, 20)]
    i0 = int(np.nanargmin(dev)) * 20
    base, rk = list(allk[i0:i0 + W]), list(allk)
    print(f'静止の基準: {i0 / 40:.1f}〜{(i0 + W) / 40:.1f} 秒 (揺れ {np.nanmin(dev) * 100:.1f} cm)、全体で一番大きい揺れ {np.nanmax(dev) * 100:.0f} cm'
          + ('  ★揺れが小さい (20 cm 未満): 結果は信用できない' if np.nanmax(dev) < 0.2 and not rocked else ''))
    B = np.median(np.array(base), axis=0); B[(B < 0.03) | (B > 60)] = np.nan
    K = np.array(rk); K[(K < 0.03) | (K > 60)] = np.nan
    with np.errstate(all='ignore'):
        lo, hi = np.nanpercentile(K, 10, axis=0), np.nanpercentile(K, 90, axis=0)
        gone = np.mean(np.isnan(K), axis=0)
    # 床: 揺らすと遠ざかる/近づく (幅 0.15 m 以上かつ距離の 5% 以上)。壁は数 cm しか変わらない
    move = ((hi - lo) > np.maximum(0.15, 0.05 * B)) | ((gone > 0.2) & (gone < 0.9))
    cand = move & np.isfinite(B)
    print(f'揺れで動いた光線 {int(cand.sum())} 本 (±{A.fov:.0f} 度の中)')
    res = fit(B, only=cand)
    try:
        np.save('/tmp/lidar_level_last.npy', np.array(rk, np.float32))   # 机上で見直す用 (再起動で消える)
    except Exception:      # noqa: BLE001
        pass
    if res is not None and max(abs(math.degrees(res[0])), abs(math.degrees(res[1]))) > 3.0:
        print(f'★当てた傾き (前 {math.degrees(res[0]):+.1f} / 左 {math.degrees(res[1]):+.1f} 度) は大きすぎる: 床ではなく近くの壁に当てた疑い。'
              '前と左右が 5 m 以上空いた所で測り直す')
    if A.png: save_png(B, None if res is None else res[2], *(res[:2] if res else (0, 0)))
    report(B, res)
    s.sendall(b'QT\n'); s.close(); sys.exit(0)

try:
    while True:
        S = np.array([scan() for _ in range(A.n)]); S[(S < 0.03) | (S > 60)] = np.nan
        with np.errstate(all='ignore'):
            R = np.nanmedian(S, axis=0)
            wid = np.nanpercentile(S, 90, axis=0) - np.nanpercentile(S, 10, axis=0)
        # 床をかすめる光線は距離が大きく揺れる (壁は 2〜3 cm、床は 6 cm 超)。まっすぐな壁を床と取り違えないため
        noisy = wid > np.maximum(0.06, 0.012 * R)
        front = np.nanmedian(R[np.abs(ANG) < math.radians(3)])
        res = fit(R, only=noisy)
        if res is None:
            far = np.nanmin([np.nanmedian(R[np.abs(ANG - math.radians(d)) < math.radians(3)]) for d in (-45, 0, 45)])
            lim = math.degrees(math.atan(H / far)) if np.isfinite(far) else 0
            HIST.clear()
            if A.png: save_png(R, None, 0, 0)
            print(f'{time.strftime("%H:%M:%S")}  床なし (前下がりは {lim:.2f} 度未満、または上向き)  正面 {front:.2f} m'
                  '  → 上向きの疑いがあるなら、床が遠くに出るまで少しだけ前を下げる')
        else:
            p, q, m = res
            HIST.append((p, q)); del HIST[:-5]
            sp = np.degrees(np.ptp(np.array(HIST), axis=0)).max() if len(HIST) >= 3 else float('nan')
            if A.png: save_png(R, m, p, q)
            pd, qd = math.degrees(p), math.degrees(q)
            fl = {d: hit(p, q, d) for d in (90, 45, 0, -45, -90)}
            # 前方で壁の下端 (30 mm) をくぐり始める距離 / 上端 120 mm を越える距離
            dn = (H - WALL_LO) / p if p > 1e-5 else math.inf
            up = (WALL_HI - H) / -p if p < -1e-5 else math.inf
            adv = []
            if pd > 0.15: adv.append(f'前を {pd:.2f} 度上げる')
            if abs(qd) > 0.15: adv.append(f'{"左" if qd > 0 else "右"}を {abs(qd):.2f} 度上げる')
            print(f'{time.strftime("%H:%M:%S")}  前下がり {pd:+.2f} 度  左下がり {qd:+.2f} 度  床の点 {int(m.sum())}  '
                  f'床に当たる: 左 {fmt(fl[90])} 左前 {fmt(fl[45])} 正面 {fmt(fl[0])} 右前 {fmt(fl[-45])} 右 {fmt(fl[-90])}  '
                  f'正面で壁の下をくぐる {fmt(dn)}' + (f' 上を越える {fmt(up)}' if math.isfinite(up) else '') +
                  (f'  ばらつき {sp:.2f} 度' if np.isfinite(sp) else '') +
                  ('  ★不安定: 床ではなく物に当てている疑い (前と左右を空ける)' if np.isfinite(sp) and sp > 0.3 else
                   ('  → ' + '・'.join(adv) if adv else '  → OK (±0.15 度以内)')))
        sys.stdout.flush()
        if A.once:
            break
except KeyboardInterrupt:
    pass
finally:
    try:
        s.sendall(b'QT\n'); time.sleep(0.1)
    except Exception:      # noqa: BLE001
        pass
    s.close()
