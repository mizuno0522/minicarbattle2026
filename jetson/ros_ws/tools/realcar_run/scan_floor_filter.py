#!/usr/bin/env python3
"""/scan_raw → /scan。LiDAR のスキャン面が前下がりで床を拾う点を捨てる。

✎ 2026-11-05 動的版 (mode:=dynamic、既定)
  旧版 (mode:=static) は床の線 x = a + b*y を固定して、その先の点を捨てていた。制動・段差で車が前のめりになると
  床の線が手前に来るので、その分の床が壁として残る。取付を精度よく水平にするのは無理なので、ソフトで追う。

  考え方: スキャン面の傾きを勾配 g = (gx, gy) で表すと、レーザ座標の点 (x, y) の床からの高さは
      z = h + gx*x + gy*y            (h: 取付高さ。小角近似)
  床に当たった点は z = 0 の直線に並ぶ (floor_check.py の直線はこれ)。壁は床から 30〜120 mm にしか無い
  (規約 p.34) ので、正しい g の下で z < 30 mm の点は物理的に床しかあり得ない。
  → 毎スキャン、床の直線を RANSAC で当て直して g を求め、z < z_cut の点を捨てる。IMU は使わない
    (遅れも較正も要らない。床が見えている瞬間に、その床から傾きを測る)。

  壁を床と取り違えない仕掛け (正面の壁に向かうときに壁を消すのが最悪の失敗):
    ★1 スキャンだけでは、まっすぐな壁と床の線は区別できない。角に向かって床が見えなくなると、RANSAC は壁を
      「床」として当て、壁の点を捨てる (単体試験で 1.5 m 以内の壁を 1 スキャン 300 点消した)。傾きの範囲・
      変化の速さ・「床より下に点が無い」の 3 つでは止まらなかった。決め手は地図:
    1. 地図で守る (MapGuard): 地図の壁から 0.12 m 以内、または 0.40 m 以内で「点の並ぶ向きが一番近い壁と平行
       (±15 度)」の点は床の当てはめに使わない。向きは位置より確かなので、前後の位置ずれに強い。
       当てた線に乗る点の 40 % 超が壁側なら、それは壁の線として退ける。地図の壁から 0.06 m 以内は捨てない
    2. 自己位置の自己点検: /fusion/loc_doubt が true、/fusion/odom が 0.10 s より古い、または壁の近く (0.25 m 以内)
       の点のうち 0.10 m 以内に乗る割合が 0.6 未満なら、そのスキャンは地図を使わない
    3. g は較正値 g0 (a, b, h から逆算) の周り ±pitch_tol / ±roll_tol、前回の g から gate_deg 以内に限る。
       床より下に点が出る g は採らない。当てはまる点が min_inliers 以上・角度の広がり min_span_deg 以上で採る
    4. 当たらないスキャンは hold_s だけ前回の g を使い、それ以降は捨てない (床が見えていない = 捨てる物が無い)
    5. 地図を使えないあいだは当て直さない。保持中の g、切れたら較正値 g0 で「床の線より 5 cm (z_cut_doubt) 以上
       先」だけ捨てる (旧版より控えめ)

  陽性対照: /scan_floor_filter/state (Float32MultiArray) に毎スキャン
      [状態 1=当てた/2=保持/3=自己位置なし/0=捨てない, pitch_deg, roll_deg, 当てはまり点数, 捨てた点数, 捨てた点の最短距離]
  を出し、filter.log に 2 秒ごとに要約を書く。「一度も採用していない」のか「床が無い」のかを区別するため。

  切り替えは動かしたまま: ros2 param set /scan_floor_filter mode static|dynamic / enable true|false
"""
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, Bool
from nav_msgs.msg import Odometry


class FloorModel:
    """ROS 非依存の本体 (単体試験はこれを直接呼ぶ)。"""

    def __init__(self, a=1.45, b=-0.66, h=0.10, pitch_tol_deg=5.0, roll_tol_deg=3.5,
                 gate_deg=0.8, gate_rate_dps=8.0, z_tol=0.012, z_cut=0.010,
                 min_inliers=25, min_span_deg=12.0, hold_s=0.15, r_min=0.25, r_max=6.0,
                 iters=64, below_tol=0.025, max_below=5, z_cut_doubt=-0.05, max_wall_frac=0.4, seed=0):
        self.h = h
        self.set_prior(a, b)
        self.pitch_tol = math.radians(pitch_tol_deg)
        self.roll_tol = math.radians(roll_tol_deg)
        self.gate = math.radians(gate_deg)
        self.gate_rate = math.radians(gate_rate_dps)
        self.z_tol, self.z_cut = z_tol, z_cut
        self.min_inl, self.min_span = min_inliers, math.radians(min_span_deg)
        self.hold_s, self.r_min, self.r_max, self.iters = hold_s, r_min, r_max, iters
        self.below_tol, self.max_below = below_tol, max_below
        self.z_cut_doubt = z_cut_doubt
        self.max_wall_frac, self.n_wall_reject = max_wall_frac, 0
        self.rng = np.random.default_rng(seed)
        self.g, self.t_ok = None, -1e9

    def set_prior(self, a, b):
        # 床の線 x = a + b*y  ⇔  gx*x + gy*y = -h  ⇒  gx = -h/a, gy = b*h/a
        self.g0 = np.array([-self.h / a, b * self.h / a])

    def _fit(self, x, y, ang, t):
        """床の直線を当てる。採れたら g、だめなら None。"""
        xa, ya = x, y
        g_ref = self.g if (self.g is not None and t - self.t_ok < 1.0) else self.g0
        gate = self.gate + self.gate_rate * min(1.0, max(0.0, t - self.t_ok))
        if g_ref is self.g0:
            gate = max(gate, self.pitch_tol)       # 見失っていたら較正値の範囲全体から探し直す
        lo = np.maximum(self.g0 - [self.pitch_tol, self.roll_tol], g_ref - gate)
        hi = np.minimum(self.g0 + [self.pitch_tol, self.roll_tol], g_ref + gate)
        if np.any(lo > hi):
            return None, 0
        # 候補: 範囲内のどれかの g で z ≈ 0 になり得る点だけ
        zl = self.h + np.where(x > 0, lo[0] * x, hi[0] * x) + np.where(y > 0, lo[1] * y, hi[1] * y)
        zh = self.h + np.where(x > 0, hi[0] * x, lo[0] * x) + np.where(y > 0, hi[1] * y, lo[1] * y)
        c = (zl <= self.z_tol) & (zh >= -self.z_tol)
        if c.sum() < self.min_inl:
            return None, int(c.sum())
        X, Y, A = x[c], y[c], ang[c]
        n = X.size
        i = self.rng.integers(0, n, self.iters); j = self.rng.integers(0, n, self.iters)
        det = X[i] * Y[j] - X[j] * Y[i]
        ok = np.abs(det) > 1e-3
        if not ok.any():
            return None, 0
        i, j, det = i[ok], j[ok], det[ok]
        gx = -self.h * (Y[j] - Y[i]) / det                # 2 点を通る z=0 の直線
        gy = -self.h * (X[i] - X[j]) / det
        G = np.stack([gx, gy], 1)
        inb = np.all((G >= lo) & (G <= hi), 1)
        if not inb.any():
            return None, 0
        G = G[inb]
        res = np.abs(self.h + G[:, :1] * X[None] + G[:, 1:] * Y[None])     # (k, n)
        cnt = (res < self.z_tol).sum(1)
        # 床より下に点があってはいけない (光線は床で止まる)。壁を床と取り違えた g では、壁の向こうへ抜けた光線
        # (角の先・横の壁の奥) が「床の下」に来る。これが 5 点を超える g は採らない
        below = ((self.h + G[:, :1] * xa[None] + G[:, 1:] * ya[None]) < -self.below_tol).sum(1)
        cnt = np.where(below <= self.max_below, cnt, 0)
        k = int(np.argmax(cnt))
        inl = res[k] < self.z_tol
        if cnt[k] < self.min_inl or np.ptp(A[inl]) < self.min_span:
            return None, int(cnt[k])
        # 当てはまった点で最小二乗し直す (範囲の外へは出さない)
        M = np.stack([X[inl], Y[inl]], 1)
        g, *_ = np.linalg.lstsq(M, np.full(M.shape[0], -self.h), rcond=None)
        g = np.clip(g, lo, hi)
        if ((self.h + g[0] * xa + g[1] * ya) < -self.below_tol).sum() > self.max_below:
            g = G[k]
        return g, int(cnt[k])

    def step(self, r, ang, t, near_map=None, keep=None):
        """r: 距離の配列 (inf/nan あり)、ang: 角度。
        near_map: 地図の壁から map_tol_fit 以内の点 (床の当てはめに使わない)。None は自己位置が使えないとき:
                  当て直さず、保持中の g か較正値 g0 (z_cut_doubt) で控えめに捨てる。
        keep:     地図の壁から map_tol_keep 以内の点 (捨てない)。
        戻り値 (捨てるマスク, 状態 1=当てた/2=保持/3=自己位置なしで較正値/0=捨てない, g, 当てはまり点数)"""
        with np.errstate(invalid='ignore'):
            v = np.isfinite(r) & (r > self.r_min) & (r < self.r_max)
        x, y = r * np.cos(ang), r * np.sin(ang)
        g, n_inl, z_cut = None, 0, self.z_cut
        if near_map is not None:
            c = v & ~near_map
            g, n_inl = self._fit(x[c], y[c], ang[c], t)
            if g is not None:
                # 当てた線に乗る点を全点で数え直し、その多くが地図の壁 (の向き) に乗っていたら、それは壁の線。
                # 自己位置が 0.2〜0.4 m ずれると壁の一部が守りから漏れ、漏れた点だけで「床」が当たってしまう
                with np.errstate(invalid='ignore'):
                    on = v & (np.abs(self.h + g[0] * x + g[1] * y) < self.z_tol)
                if (on & near_map).sum() > self.max_wall_frac * max(1, on.sum()):
                    g, self.n_wall_reject = None, self.n_wall_reject + 1
        state = 1
        if g is not None:
            self.g, self.t_ok = g, t
        elif self.g is not None and t - self.t_ok < self.hold_s:
            g, state = self.g, 2
        elif near_map is None:
            g, state, z_cut = self.g0, 3, self.z_cut_doubt
        else:
            state = 0
        drop = np.zeros(r.shape, bool)
        if g is not None:
            with np.errstate(invalid='ignore'):
                drop = v & (self.h + g[0] * x + g[1] * y < z_cut)
            if keep is not None:
                drop &= ~keep
        return drop, state, g, n_inl


class MapGuard:
    """地図の壁で「床の当てはめに使わない点」と「捨てない点」を決める。df は scan_match.DistanceField。

    自己位置は前後に 0.1〜0.4 m ずれる (トンネル出口・直線の前向きの直し)。距離だけで守ると、ずれた分だけ
    正面の壁が守りから外れ、そこを床として当ててしまう (単体試験: 誤差 0.3 m で 1.5 m 以内の壁を 1587 点消した)。
    向き (ヨー) は位置よりずっと確かなので、「点の並ぶ向きが一番近い地図の壁と平行」なら tol_dir まで広げて守る。
    床の線は車に対して約 33 度 (b=-0.66) 傾いて並ぶので、壁と平行になる場面は限られる。"""

    def __init__(self, df, walls, tol_fit=0.12, tol_dir=0.40, tol_keep=0.06, cos_par=0.966, nb=16, min_frac=0.6):
        import cv2
        self.df = df
        # 格子ごとに「一番近い壁の線分の向き」を持つ (距離場の勾配は壁の上で 0 になって向きが出ないので使わない)
        img = np.full((df.ny, df.nx), 255, np.uint8)
        sid = np.full((df.ny, df.nx), -1, np.int32)
        w = np.asarray(walls, float)
        for i, (x0, y0, x1, y1) in enumerate(w):
            p0, p1 = df._to_px(x0, y0), df._to_px(x1, y1)
            cv2.line(img, p0, p1, 0, 1)
            m = np.zeros_like(img); cv2.line(m, p0, p1, 1, 1); sid[m > 0] = i
        _, lab = cv2.distanceTransformWithLabels(img, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
        zy, zx = np.nonzero(img == 0)
        lab_seg = np.full(lab.max() + 1, -1, np.int32)
        lab_seg[lab[zy, zx]] = sid[zy, zx]
        seg = lab_seg[lab]
        ux, uy = w[:, 2] - w[:, 0], w[:, 3] - w[:, 1]
        L = np.hypot(ux, uy) + 1e-9
        self.ux_, self.uy_ = (ux / L)[seg], (uy / L)[seg]       # 一番近い壁の向き (単位ベクトル)
        self.tol_fit, self.tol_dir, self.tol_keep, self.cos_par, self.nb = tol_fit, tol_dir, tol_keep, cos_par, nb
        self.min_frac, self.frac = min_frac, 0.0

    def masks(self, r, ang, px, py, yaw):
        df = self.df
        v = np.isfinite(r)
        rr = np.where(v, r, 0.0)
        X = px + rr * np.cos(yaw + ang); Y = py + rr * np.sin(yaw + ang)
        ix = np.rint((X - df.x_min) / df.res).astype(np.int64)
        iy = np.rint((Y - df.y_min) / df.res).astype(np.int64)
        ok = v & (ix >= 0) & (ix < df.nx) & (iy >= 0) & (iy < df.ny)
        d = np.full(r.shape, np.inf); wux = np.zeros(r.shape); wuy = np.zeros(r.shape)
        d[ok] = df.field[iy[ok], ix[ok]]; wux[ok] = self.ux_[iy[ok], ix[ok]]; wuy[ok] = self.uy_[iy[ok], ix[ok]]
        # 点の並ぶ向き: 前後 nb 本の点を結ぶ。距離が飛ぶ所 (物の縁) は向きを出さない
        k = self.nb
        tx = np.zeros(r.shape); ty = np.zeros(r.shape); good = np.zeros(r.shape, bool)
        tx[k:-k] = X[2 * k:] - X[:-2 * k]; ty[k:-k] = Y[2 * k:] - Y[:-2 * k]
        L = np.hypot(tx, ty)
        good[k:-k] = v[2 * k:] & v[:-2 * k] & v[k:-k]
        good &= (L > 1e-3) & (L < 0.02 + 2 * k * np.abs(ang[1] - ang[0]) * rr * 6)
        par = good & (np.abs(tx * wux + ty * wuy) > self.cos_par * L)       # 並ぶ向きが壁と平行
        # 自己位置の自己点検: 壁の近く (0.25 m 以内) の点のうち 0.10 m 以内に乗る割合が min_frac 未満なら、地図と実物が
        # ずれている。そのスキャンは地図を使わない (None を返す → 当て直さず控えめに捨てる)。床の点は壁から離れて
        # いるので割合に入らない
        n25 = int((d < 0.25).sum())
        self.frac = (d < 0.10).sum() / max(1, n25)
        if n25 < 30 or self.frac < self.min_frac:
            return None, None
        near = ok & ((d < self.tol_fit) | (par & (d < self.tol_dir)))
        keep = ok & (d < self.tol_keep)
        return near, keep


def load_map_guard(log):
    """地図 (course.WALLS_M) と距離場 (scan_match.DistanceField) を読む。読めなければ None (地図なしで控えめに動く)。
    sensor_fusion と同じく install ツリー → ソースツリーの順に探す。黙って無効にならないよう必ずログを出す。"""
    import os, sys
    here = os.path.dirname(os.path.realpath(__file__))
    cands = []
    try:
        from ament_index_python.packages import get_package_prefix
        for pkg in ('minicar_sim', 'minicar_fusion'):
            cands.append(os.path.join(get_package_prefix(pkg), 'lib', pkg))
    except Exception:      # noqa: BLE001
        pass
    for rel in ('../../src/minicar_sim/scripts', '../../src/minicar_fusion/scripts',
                '/home/jetson/ros_ws/src/minicar_sim/scripts', '/home/jetson/ros_ws/src/minicar_fusion/scripts'):
        cands.append(os.path.normpath(os.path.join(here, rel)))
    for c in cands:
        if os.path.isdir(c) and c not in sys.path:
            sys.path.append(c)
    try:
        from course import WALLS_M
        from scan_match import DistanceField
        mg = MapGuard(DistanceField(list(WALLS_M), res=0.02), list(WALLS_M))
        log.info(f'地図の壁 {len(WALLS_M)} 枚で守る (壁と取り違えた床の当てはめを捨てる)')
        return mg
    except Exception as e:      # noqa: BLE001
        log.error(f'★ 地図を読めない ({e})。床は当て直さず、較正値で控えめに捨てるだけになる')
        return None


class F(Node):
    def __init__(self):
        super().__init__('scan_floor_filter')
        P = self.declare_parameter
        P('enable', False)
        P('mode', 'dynamic')            # dynamic | static (旧版: 床の線より先を全部捨てる)
        # ✎ 11/5 既定を今の台 (10/29 作り直し・輪ゴム留め。11/4 夜実測: 高さ 0.08 m・前下がり 0.93 度) に合わせた。
        #   旧既定 a=1.55 b=-0.66 h=0.10 は 10/29 より前の台 (前下がり約 3.7 度)。これのまま自己位置が使えない (状態 3) と、
        #   10/29 の録画 13 本で 1.94 m より先の本物の壁を 1 本あたり最大 378 万点捨てた。今の値なら状態 3 で捨てる点は 0
        P('a', 4.93); P('b', 0.0)       # 静止時の床の線 x = a + b*y (a = h / tan(pitch))。floor_check.py --apply でも入る
        P('static_margin_m', 0.10)      # mode static のとき、床の線からこれだけ手前で切る (旧版の動き)
        P('h', 0.08)                    # 取付高さ (11/4 実測 8 cm。lidar.launch.py の lidar_mount_z_m 既定 0.10 とは別)
        P('pitch_tol_deg', 5.0); P('roll_tol_deg', 3.5)
        P('gate_deg', 0.8); P('z_cut_m', 0.010); P('min_inliers', 25)
        P('use_map', True)              # false: 地図を使わない (当て直さず較正値で控えめに捨てる)
        P('pose_max_age_s', 0.10)
        P('lidar_mount_x_m', 0.0); P('lidar_mount_y_m', 0.0); P('lidar_mount_yaw_rad', 0.0)   # fusion.yaml と同じ値
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.pub_st = self.create_publisher(Float32MultiArray, '/scan_floor_filter/state', 10)
        self.create_subscription(LaserScan, '/scan_raw', self.cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/fusion/odom', self.cb_odom, 10)
        self.create_subscription(Bool, '/fusion/loc_doubt', self.cb_doubt, 10)
        self.mg = load_map_guard(self.get_logger())
        self.pose, self.t_pose, self.doubt = None, -1e9, False
        self.ang = None
        self.fm = None
        self.key = None
        self.stat = dict(n=0, ok=0, hold=0, nomap=0, none=0, drop=0, wrej=0, pmin=1e9, pmax=-1e9, t=time.monotonic())

    def cb_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        self.t_pose = time.monotonic()

    def cb_doubt(self, m):
        self.doubt = bool(m.data)

    def _model(self):
        gp = lambda k: self.get_parameter(k).value
        key = tuple(gp(k) for k in ('a', 'b', 'h', 'pitch_tol_deg', 'roll_tol_deg', 'gate_deg', 'z_cut_m', 'min_inliers'))
        if key != self.key:            # パラメータが変わったら作り直す (動かしたまま変えられる)
            a, b, h, pt, rt, gd, zc, mi = key
            self.fm = FloorModel(a=float(a), b=float(b), h=float(h), pitch_tol_deg=float(pt),
                                 roll_tol_deg=float(rt), gate_deg=float(gd), z_cut=float(zc),
                                 min_inliers=int(mi))
            self.key = key
            self.get_logger().info(f'床モデル: a={a} b={b} h={h} → 較正の傾き '
                                   f'pitch {math.degrees(-self.fm.g0[0]):+.2f} deg / roll {math.degrees(self.fm.g0[1]):+.2f} deg')
        return self.fm

    def _masks(self, r):
        """地図の壁のマスク。自己位置が使えない (古い・疑わしい・地図なし・自己点検で不合格) なら (None, None)。"""
        gp = lambda k: self.get_parameter(k).value
        if (self.mg is None or not gp('use_map') or self.pose is None or self.doubt
                or time.monotonic() - self.t_pose > float(gp('pose_max_age_s'))):
            return None, None
        x, y, yaw = self.pose
        mx, my, myaw = float(gp('lidar_mount_x_m')), float(gp('lidar_mount_y_m')), float(gp('lidar_mount_yaw_rad'))
        c, s = math.cos(yaw), math.sin(yaw)
        return self.mg.masks(r, self.ang, x + c * mx - s * my, y + s * mx + c * my, yaw + myaw)

    def cb(self, m):
        if self.get_parameter('enable').value:
            r = np.asarray(m.ranges, dtype=np.float32)
            if self.ang is None or self.ang.size != r.size:
                self.ang = m.angle_min + np.arange(r.size) * m.angle_increment
                self.c, self.s = np.cos(self.ang), np.sin(self.ang)
            if self.get_parameter('mode').value == 'static':
                a = float(self.get_parameter('a').value) - float(self.get_parameter('static_margin_m').value)
                b = float(self.get_parameter('b').value)
                with np.errstate(invalid='ignore'):
                    far = r * self.c > a + b * r * self.s
                r[far] = math.inf
            else:
                fm = self._model()
                t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
                rf = r.astype(float)
                near, keep = self._masks(rf)
                wr0 = fm.n_wall_reject
                drop, state, g, n_inl = fm.step(rf, self.ang, t, near, keep)
                rmin = float(np.min(r[drop])) if drop.any() else 0.0
                r[drop] = math.inf
                pitch = math.degrees(-g[0]) if g is not None else float('nan')
                roll = math.degrees(g[1]) if g is not None else float('nan')
                self.pub_st.publish(Float32MultiArray(data=[float(state), pitch, roll, float(n_inl),
                                                            float(drop.sum()), rmin]))
                self._summary(state, pitch, int(drop.sum()), fm.n_wall_reject - wr0)
            m.ranges = r.tolist()
        self.pub.publish(m)

    def _summary(self, state, pitch, nd, wrej):
        s = self.stat
        s['n'] += 1; s['drop'] += nd; s['wrej'] += wrej
        s[{1: 'ok', 2: 'hold', 3: 'nomap', 0: 'none'}[state]] += 1
        if state in (1, 2):
            s['pmin'] = min(s['pmin'], pitch); s['pmax'] = max(s['pmax'], pitch)
        now = time.monotonic()
        if now - s['t'] >= 2.0:
            pr = f"pitch {s['pmin']:+.2f}〜{s['pmax']:+.2f} deg" if s['pmax'] > -1e9 else 'pitch -'
            self.get_logger().info(f"{s['n']} スキャン: 床を当てた {s['ok']} / 保持 {s['hold']} / 自己位置なし {s['nomap']} / "
                                   f"捨てず {s['none']} / 壁の線として退けた {s['wrej']} / "
                                   f"捨てた点 {s['drop'] / max(1, s['n']):.1f} 点/スキャン / {pr}")
            self.stat = dict(n=0, ok=0, hold=0, nomap=0, none=0, drop=0, wrej=0, pmin=1e9, pmax=-1e9, t=now)


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(F())