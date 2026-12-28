#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
車体固定のローカル占有格子 (ROS 非依存)。

測距系 (LiDAR / ToF x4 / 超音波) とカメラ由来の情報 (コリドー / 他車) を
1 枚の格子にまとめる。BEV を持たない wall_follow が「左右の点」しか
見られないのに対し、格子にすると「どこを通れるか」を経路計画に渡せる。

座標系は base_link (x 前方 [m], y 左方 [m])。格子は毎周期作り直す
(車体固定なので履歴を持つ必要がない = 自己位置誤差が混入しない)。

セル値:
  UNKNOWN(-1) 未観測 / FREE(0) 空き / OCC(100) LiDAR で見えた障害物 /
  OCC_PRIOR(99) それ以外の障害物 (進入回避領域の境界・コリドーの壁・
                超音波: ビームが広く、狭い道では両脇の壁を正面の障害物として拾う・
                ToF: 1 本ずつの点で、壁の点が離れた小さな塊に見える)
  OCC_MAP(98) LiDAR で見えたが地図の壁に重なる点 (自己位置が確かなときだけ分ける。✎ 2026-10-02)
  読む側は 50 以上を障害物として扱えば従来どおり。100 だけを見れば
  「いまセンサに写っている物」になる (MPPI の回り込み判定が使う)
"""

import math

import numpy as np
import cv2

UNKNOWN = -1
FREE = 0
OCC = 100
OCC_PRIOR = 99
OCC_MAP = 98


class LocalGrid:

    def __init__(self, x_min=-0.30, x_max=2.50, y_min=-1.20, y_max=1.20,
                 res=0.05):
        self.res = float(res)
        self.x_min, self.x_max = float(x_min), float(x_max)
        self.y_min, self.y_max = float(y_min), float(y_max)
        self.nx = int(round((self.x_max - self.x_min) / self.res))
        self.ny = int(round((self.y_max - self.y_min) / self.res))
        # 画像として扱う: row = x 方向, col = y 方向
        self.occ = np.zeros((self.nx, self.ny), np.uint8)
        self.sensed = np.zeros((self.nx, self.ny), np.uint8)   # 測距で見えた障害物
        self.known = np.zeros((self.nx, self.ny), np.uint8)
        self.mapw = np.zeros((self.nx, self.ny), np.uint8)   # 地図の壁に重なる測距の点
        self._dist = None

    # -----------------------------------------------------------------
    def clear(self):
        self.occ[:] = 0
        self.sensed[:] = 0
        self.known[:] = 0
        self.mapw[:] = 0
        self._dist = None

    def in_bounds(self, x, y):
        return (self.x_min <= x < self.x_max) and (self.y_min <= y < self.y_max)

    def cell(self, x, y):
        i = int((x - self.x_min) / self.res)
        j = int((y - self.y_min) / self.res)
        return i, j

    def cell_center(self, i, j):
        return (self.x_min + (i + 0.5) * self.res,
                self.y_min + (j + 0.5) * self.res)

    # -----------------------------------------------------------------
    def add_ray(self, angle, distance, max_range, hit_radius=0.03, prior=False):
        """
        1 本のビーム。手前は空き、当たった所は障害物として塗る。

        distance >= max_range のときは「当たらなかった」= 空きだけを塗る。
        hit_radius はセンサの横方向の不確かさ (超音波は広いビーム幅を持つ)。
        """
        hit = distance < max_range - 1e-6
        end = min(distance, max_range)
        # 手前を空きに
        n = max(1, int(end / self.res))
        for k in range(n):
            r = (k + 0.5) * self.res
            x, y = r * math.cos(angle), r * math.sin(angle)
            if not self.in_bounds(x, y):
                break
            i, j = self.cell(x, y)
            self.known[i, j] = 1
        if hit:
            x, y = end * math.cos(angle), end * math.sin(angle)
            self.add_point(x, y, hit_radius, prior=prior)

    def add_point(self, x, y, radius=0.03, prior=False):
        """障害物点 (半径付き)。prior=True は地図やカメラから置いた点。"""
        if not self.in_bounds(x, y):
            return
        i, j = self.cell(x, y)
        r = max(0, int(round(radius / self.res)))
        i0, i1 = max(0, i - r), min(self.nx, i + r + 1)
        j0, j1 = max(0, j - r), min(self.ny, j + r + 1)
        self.occ[i0:i1, j0:j1] = 1
        if not prior:
            self.sensed[i0:i1, j0:j1] = 1
        self.known[i0:i1, j0:j1] = 1
        self._dist = None

    def add_scan(self, angles, ranges, max_range, hit_radius=0.03,
                 stride=1, origin_x=0.0, origin_y=0.0, mount_yaw=0.0,
                 min_range=0.02, hit_stride=1):
        """
        LiDAR スキャンをまとめて入れる (numpy 前提で高速に)。

        stride は空きのレイ掃引 (1 ビーム 60 サンプルで重い) の間引き、
        hit_stride は当たった点の間引き。当たった点は安いので既定で全点入れる。
        ここを間引くと壁をかすめる角度で点がまばらになり、MPPI の
        path_obstacles が壁の点を「小さな塊 (障害物)」と取り違える。

        origin_* / mount_yaw は LiDAR の取付位置 (base_link 基準)。実機は
        車体前方マウントなので、ビームの起点も当たった点もこのぶん平行移動
        させないと格子が前後にずれる (既定 0 = 車体中心マウント)。

        min_range は LaserScan.range_min を渡すこと。旧 LiDAR (UST-20LX) の下限は
        0.06m で、それ未満の値は「反射が返らなかった」印として出てくる。
        固定値で切ると機体の直近に幻の障害物を置くことになる。
        """
        angles = np.asarray(angles, float) + mount_yaw
        ranges = np.asarray(ranges, float)
        good = np.isfinite(ranges) & (ranges > max(0.02, min_range))
        # --- 空き: ビームに沿ってサンプル ---
        fa, fr = angles[::stride], ranges[::stride]
        fg = good[::stride]
        fa, fr = fa[fg], fr[fg]
        if fa.size:
            steps = np.arange(0.5, 60.0)  # セル半分刻みで最大 3m 相当
            rr = steps[None, :] * self.res
            mask = rr <= fr[:, None]
            xs = (origin_x + rr * np.cos(fa)[:, None])[mask]
            ys = (origin_y + rr * np.sin(fa)[:, None])[mask]
            self._mark(xs, ys, occupied=False)
        # --- 当たった点 ---
        ha, hr = angles[::hit_stride], ranges[::hit_stride]
        hit = good[::hit_stride] & (hr < (max_range - 1e-6))
        hx = origin_x + (hr[hit] * np.cos(ha[hit]))
        hy = origin_y + (hr[hit] * np.sin(ha[hit]))
        self._mark(hx, hy, occupied=True, radius=hit_radius)

    def _mark(self, xs, ys, occupied, radius=0.0):
        if len(xs) == 0:
            return
        ii = ((xs - self.x_min) / self.res).astype(np.int32)
        jj = ((ys - self.y_min) / self.res).astype(np.int32)
        ok = (ii >= 0) & (ii < self.nx) & (jj >= 0) & (jj < self.ny)
        ii, jj = ii[ok], jj[ok]
        self.known[ii, jj] = 1
        if occupied:
            self.occ[ii, jj] = 1
            self.sensed[ii, jj] = 1
            r = int(round(radius / self.res))
            for di in range(-r, r + 1):
                for dj in range(-r, r + 1):
                    i2 = np.clip(ii + di, 0, self.nx - 1)
                    j2 = np.clip(jj + dj, 0, self.ny - 1)
                    self.occ[i2, j2] = 1
                    self.sensed[i2, j2] = 1
                    self.known[i2, j2] = 1
            self._dist = None

    # -----------------------------------------------------------------
    def add_corridor(self, half_width, cte, heading_err, length=2.0):
        """
        カメラのコリドー情報を「両脇の壁」として入れる。

        lane_detector は中心線と幅しか出さないので、中心線から半幅の位置に
        壁があるものとして点を置く。測距が届かない遠方を埋めるのが目的。
        """
        n = max(2, int(length / self.res))
        for k in range(n):
            x = (k + 0.5) * self.res
            yc = -cte + math.tan(heading_err) * x
            for side in (+1.0, -1.0):
                self.add_point(x, yc + side * half_width, 0.02, prior=True)

    # -----------------------------------------------------------------
    def finish(self, unknown_is_free=True):
        """距離変換を計算する。以後 clearance_at() が使える。"""
        free = np.ones((self.nx, self.ny), np.uint8)
        free[self.occ > 0] = 0
        if not unknown_is_free:
            free[self.known == 0] = 0
        # 枠は「空き」で埋める。格子の端を障害物扱いにすると、単に観測範囲が
        # 尽きただけの場所でクリアランスが小さく出て、経路計画が不必要に
        # 手前で詰まってしまう。格子の外に出た点は clearance_at() 側で 0 になる。
        pad = np.ones((self.nx + 2, self.ny + 2), np.uint8)
        pad[1:-1, 1:-1] = free
        d = cv2.distanceTransform(pad, cv2.DIST_L2, 3)
        self._dist = d[1:-1, 1:-1] * self.res
        return self._dist

    def clearance_at(self, x, y):
        """(x,y) から最も近い障害物までの距離 [m]。格子外は 0。"""
        if self._dist is None:
            self.finish()
        if not self.in_bounds(x, y):
            return 0.0
        i, j = self.cell(x, y)
        return float(self._dist[i, j])

    def clearance_along(self, xs, ys):
        """経路上の最小クリアランス。"""
        if self._dist is None:
            self.finish()
        m = float('inf')
        for x, y in zip(xs, ys):
            m = min(m, self.clearance_at(x, y))
            if m <= 0.0:
                break
        return m

    def free_ahead(self, angle=0.0, max_range=None):
        """指定方向に何 m 進めるか (障害物セルに当たるまで)。"""
        if max_range is None:
            max_range = self.x_max
        n = int(max_range / self.res)
        for k in range(n):
            r = (k + 0.5) * self.res
            x, y = r * math.cos(angle), r * math.sin(angle)
            if not self.in_bounds(x, y):
                return r
            i, j = self.cell(x, y)
            if self.occ[i, j]:
                return r
        return max_range

    def side_clearance(self):
        """真横 (±90°) の空き距離。左, 右。"""
        return (self.free_ahead(math.pi / 2, abs(self.y_max)),
                self.free_ahead(-math.pi / 2, abs(self.y_min)))

    # -----------------------------------------------------------------
    def mark_map_walls(self, wall_dist, px, py, yaw, tol, body_m=0.18, min_frac=0.5):
        """
        測距の点のうち地図の壁から tol 以内のものを「地図の壁」(OCC_MAP) に分ける。
        壁際に止まった車は太らせると壁とつながり「長い塊 = 壁」として落ちる。
        右上の角の出口で詰まった車に、角を回ってきた MPPI が 0.5 m で初めて気づいて
        追突した (3 台戦の強い追突の大半。✎ 2026-10-02)。壁の点を除けば車だけの塊になる。
        wall_dist(xs, ys) は地図座標の点の壁までの距離 [m]、(px, py, yaw) は自車の姿勢。
        """
        ii, jj = np.nonzero(self.sensed)
        if ii.size == 0:
            return 0
        bx = self.x_min + (ii + 0.5) * self.res
        by = self.y_min + (jj + 0.5) * self.res
        c, s = math.cos(yaw), math.sin(yaw)
        d = wall_dist(px + c * bx - s * by, py + s * bx + c * by)
        m = d < tol
        if float(np.count_nonzero(m)) < min_frac * m.size:
            # 地図の壁に重なる点が少ない = 自己位置が合っていない (似た通路に吸着など)。分けると実物の壁が残って
            # 他車と取り違える (ocs で正面衝突のあと、壁の角を「後ろにつく」で 41 回)。この周期は分けない
            return 0
        # 残った点を塊にし、どの点も壁から body_m 以内の塊は壁のかけら (自己位置のずれで tol を外れた壁の点) とみなす。
        # 車は幅 0.19 m あるので、壁際に止まっていても向こう側の面は壁から離れる。点ごとの判定だけだと、⑤で
        # 自己位置が横に 0.1 m ずれた周期に壁の点が切れ切れに残り、単独走行で「後ろにつく」が出た
        keep = ~m
        if np.any(keep):
            g = np.zeros((self.nx, self.ny), np.uint8)
            g[ii[keep], jj[keep]] = 1
            n, lab = cv2.connectedComponents(cv2.dilate(g, np.ones((3, 3), np.uint8)), connectivity=8)
            lk = lab[ii, jj]
            far = np.zeros(n, np.float32)
            np.maximum.at(far, lk[keep], d[keep])
            m |= keep & (far[lk] < body_m)
        self.sensed[ii[m], jj[m]] = 0
        self.mapw[ii[m], jj[m]] = 1
        return int(np.count_nonzero(m))

    def to_int8(self):
        """OccupancyGrid の data 配列 (row-major, y 方向が x 軸)。"""
        out = np.full((self.nx, self.ny), UNKNOWN, np.int8)
        out[self.known > 0] = FREE
        out[self.occ > 0] = OCC_PRIOR
        out[(self.mapw > 0) & (self.occ > 0)] = OCC_MAP
        out[self.sensed > 0] = OCC
        # OccupancyGrid は (row=y, col=x) なので転置して返す
        return out.T.reshape(-1)
