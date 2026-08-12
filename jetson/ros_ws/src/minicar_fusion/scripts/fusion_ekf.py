#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
姿勢・速度フュージョンの中身 (ROS 非依存)。単体テストできるようにしてある。

  YawEkf        : ジャイロ積分 + 地磁気方位で「ヨー角とジャイロバイアス」を推定
  HardIron      : 地磁気のハードアイアン (固定オフセット) を走行中に自動推定
  blend_speed   : 車輪速 (RPM) と対地速度 (カメラ BEV) の融合とスリップ率

なぜバイアスまで推定するか:
  MPU9250 のジャイロは温度で 0.5〜1 deg/s 平気でずれる。3 分走ると
  積分ヨーは 90〜180 度ずれうるので、ヨーだけを推定しても足りない。
  地磁気は会場 (SUS 支柱・鉄骨・ステージライト) で局所的に暴れるため、
  「素直に信じる」のではなく、磁場の大きさと残差でゲートしてから使う。
"""

import math


def wrap_pi(a):
    """角度を (-pi, pi] に畳む。"""
    return math.atan2(math.sin(a), math.cos(a))


class YawEkf:
    """
    状態 x = [yaw, gyro_bias] の 2 状態 EKF。

    予測: yaw += (gyro - bias) * dt          (bias は定数モデル + ランダムウォーク)
    更新: 地磁気方位 z に対し h(x) = yaw     (角度差は wrap してから使う)
    """

    def __init__(self, yaw0=0.0, sigma_yaw0=0.35, sigma_bias0=0.02,
                 q_yaw=0.004, q_bias=2.0e-6, r_mag=0.30):
        self.yaw = float(yaw0)
        self.bias = 0.0
        # 共分散 (2x2 を素の変数で持つ。行列演算を使うほどの規模ではない)
        self.p00 = sigma_yaw0 ** 2
        self.p01 = 0.0
        self.p11 = sigma_bias0 ** 2
        self.q_yaw = float(q_yaw)       # ヨーのプロセスノイズ [rad^2/s]
        self.q_bias = float(q_bias)     # バイアスのランダムウォーク [rad^2/s^3]
        self.r_mag = float(r_mag) ** 2  # 地磁気方位の分散 [rad^2]
        self.n_mag_used = 0
        self.n_mag_rejected = 0

    # -----------------------------------------------------------------
    def predict(self, gyro_z, dt):
        if dt <= 0.0 or dt > 0.5:
            return
        self.yaw = wrap_pi(self.yaw + (gyro_z - self.bias) * dt)
        # F = [[1, -dt], [0, 1]]
        p00 = self.p00 - dt * (self.p01 + self.p01) + dt * dt * self.p11
        p01 = self.p01 - dt * self.p11
        p11 = self.p11
        self.p00 = p00 + self.q_yaw * dt
        self.p01 = p01
        self.p11 = p11 + self.q_bias * dt

    # -----------------------------------------------------------------
    def update_heading(self, z_yaw, r_scale=1.0, max_innovation=None):
        """
        地磁気などの絶対方位で更新する。

        max_innovation を与えると、それを超える残差は「擾乱」とみなして捨てる。
        戻り値: 採用したら True。
        """
        y = wrap_pi(z_yaw - self.yaw)
        if max_innovation is not None and abs(y) > max_innovation:
            self.n_mag_rejected += 1
            return False
        r = self.r_mag * max(1e-3, r_scale)
        s = self.p00 + r
        k0 = self.p00 / s
        k1 = self.p01 / s
        self.yaw = wrap_pi(self.yaw + k0 * y)
        self.bias += k1 * y
        p00 = (1.0 - k0) * self.p00
        p01 = (1.0 - k0) * self.p01
        p11 = self.p11 - k1 * self.p01
        self.p00, self.p01, self.p11 = p00, p01, p11
        self.n_mag_used += 1
        return True

    @property
    def yaw_sigma(self):
        return math.sqrt(max(0.0, self.p00))


class HardIron:
    """
    地磁気のハードアイアン推定 (直近サンプルの円フィット)。

    水平磁場は、車が一周すれば原点まわりの円を描く。鉄が近くにあると
    その円の中心がずれる (= ハードアイアン)。min/max の中点法は、
    最大値と最小値を観測する時刻がずれるぶんだけ偏るので、
    直近サンプルへの最小二乗円フィットで中心を求める。

      bx^2 + by^2 = 2*ox*bx + 2*oy*by + (r^2 - ox^2 - oy^2)

    は (ox, oy, c) について線形なので、最小二乗で一発で解ける。
    方位が偏った区間 (直線走行) だけでは解けないため、観測した方位の
    分布 (8 分割) が十分埋まるまで ready にしない。
    """

    def __init__(self, max_samples=400, min_sector_coverage=6,
                 min_span_ut=8.0, min_sample_dist_ut=0.8):
        self.max_samples = int(max_samples)
        self.min_cov = int(min_sector_coverage)
        self.min_span = float(min_span_ut)
        self.min_dist = float(min_sample_dist_ut)
        self._pts = []
        self._sectors = set()
        self._offset = (0.0, 0.0)
        self._dirty = True

    def add(self, bx, by):
        if self._pts:
            lx, ly = self._pts[-1]
            if math.hypot(bx - lx, by - ly) < self.min_dist:
                return
        self._pts.append((bx, by))
        if len(self._pts) > self.max_samples:
            self._pts.pop(0)
        self._sectors.add(int((math.atan2(by, bx) + math.pi) / (math.pi / 4)) % 8)
        self._dirty = True

    @property
    def ready(self):
        if len(self._pts) < 24 or len(self._sectors) < self.min_cov:
            return False
        xs = [p[0] for p in self._pts]
        ys = [p[1] for p in self._pts]
        return ((max(xs) - min(xs)) > self.min_span
                and (max(ys) - min(ys)) > self.min_span)

    @property
    def offset(self):
        if not self._dirty:
            return self._offset
        if len(self._pts) < 24:
            return self._offset
        # 正規方程式 (3x3) を素で解く。numpy に依存させないための手計算。
        s = [[0.0] * 3 for _ in range(3)]
        t = [0.0] * 3
        for bx, by in self._pts:
            a = (2.0 * bx, 2.0 * by, 1.0)
            b = bx * bx + by * by
            for i in range(3):
                t[i] += a[i] * b
                for j in range(3):
                    s[i][j] += a[i] * a[j]
        sol = _solve3(s, t)
        if sol is not None:
            self._offset = (sol[0], sol[1])
        self._dirty = False
        return self._offset

    def corrected(self, bx, by):
        ox, oy = self.offset
        return bx - ox, by - oy


def _solve3(a, b):
    """3x3 の連立一次方程式をガウス消去で解く。特異なら None。"""
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-9:
            return None
        m[col], m[piv] = m[piv], m[col]
        pv = m[col][col]
        m[col] = [v / pv for v in m[col]]
        for r in range(3):
            if r == col:
                continue
            f = m[r][col]
            if f:
                m[r] = [v - f * w for v, w in zip(m[r], m[col])]
    return [m[0][3], m[1][3], m[2][3]]


def mag_heading(bx, by):
    """車体座標の水平磁場から方位を出す (センサ x 前方 / y 左方)。"""
    return wrap_pi(-math.atan2(by, bx))


def blend_speed(wheel_speed, ground_speed, ground_fresh,
                slip_prev=0.0, alpha=0.3, max_slip=0.6):
    """
    車輪速と対地速度から速度とスリップ率を出す。

    低μ路(④)では車輪が空転して wheel_speed が過大になる。対地速度
    (lane_detector の BEV 位相相関) が使えるときはそちらを重み付きで採用し、
    スリップ率も更新する。使えないときは直前のスリップ率で車輪速を補正する。
    """
    if ground_fresh and wheel_speed > 0.15:
        slip = 1.0 - (ground_speed / wheel_speed)
        slip = max(0.0, min(max_slip, slip))
        slip = (1.0 - alpha) * slip_prev + alpha * slip
        speed = 0.35 * wheel_speed * (1.0 - slip) + 0.65 * ground_speed
    else:
        slip = slip_prev
        speed = wheel_speed * (1.0 - slip)
    return speed, slip
