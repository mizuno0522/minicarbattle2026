#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
既知の壁地図に LiDAR スキャンを合わせて自己位置を補正する (ROS 非依存)。

なぜ要るか:
  推測航法 (RPM + IMU + 地磁気) は 1 周で 1m 級にずれる。コースは蛇行して
  いて隣のレーンが逆向きに走っているので、1m ずれると「隣の逆走レーン」に
  参照ラインが吸着し、走行ラインの精度が根本的に頭打ちになる。
  壁の位置は事前に分かっている (レギュレーション図面) ので、LiDAR の点群を
  その地図に合わせれば、外部測位なしで位置を締められる。

やり方 (小規模なので素直に):
  1. 地図 (線分群) を距離場 (占有格子の距離変換) にしておく。
     1 回だけ作れば、以後の照合は「点を引いて距離を読む」だけで済む。
  2. スキャン点を候補姿勢で地図座標へ変換し、距離場の値の二乗和をコストにする。
  3. 粗い格子探索 → 細かい格子探索 の 2 段で最小化する (ICP より頑健で、
     反復の発散が無い。点数を間引けば Jetson でも 10Hz 出せる)。

外部測位ではなく「車載センサ + 事前に持っている地図」なのでレギュレーション上も問題ない。
"""

import math

import numpy as np
import cv2


class DistanceField:
    """壁線分から作る距離場 (格子)。読み取りは O(1)。"""

    def __init__(self, walls, res=0.02, margin=0.5):
        w = np.asarray(walls, dtype=float)
        self.res = float(res)
        self.x_min = float(min(w[:, 0].min(), w[:, 2].min())) - margin
        self.y_min = float(min(w[:, 1].min(), w[:, 3].min())) - margin
        x_max = float(max(w[:, 0].max(), w[:, 2].max())) + margin
        y_max = float(max(w[:, 1].max(), w[:, 3].max())) + margin
        self.nx = int(math.ceil((x_max - self.x_min) / self.res))
        self.ny = int(math.ceil((y_max - self.y_min) / self.res))

        occ = np.ones((self.ny, self.nx), np.uint8)      # 255=空き, 0=壁
        occ[:] = 255
        for x0, y0, x1, y1 in w:
            p0 = self._to_px(x0, y0)
            p1 = self._to_px(x1, y1)
            cv2.line(occ, p0, p1, 0, 1)
        # 壁からの距離 [m]
        self.field = cv2.distanceTransform(occ, cv2.DIST_L2, 5) * self.res
        # 外周の壁の外側 (格子の隅から壁を越えずに行ける所)。壁の線の小さなすき間 (0.1 m 以下) は塞いでから塗る
        closed = cv2.erode(occ, np.ones((7, 7), np.uint8))
        cv2.floodFill(closed, None, (0, 0), 128)
        self.outside = closed == 128

    def _to_px(self, x, y):
        return (int(round((x - self.x_min) / self.res)),
                int(round((y - self.y_min) / self.res)))

    def beyond(self, xs, ys, margin=0.25):
        """点群 (地図座標) が外周の壁の外にあり、かつ壁から margin 以上離れているか。格子の外も True。
        壁が低い所では LiDAR が壁の上を越えてコースの外の物を拾う。そういう点は地図に載せようがない。"""
        ix = np.rint((xs - self.x_min) / self.res).astype(np.int32)
        iy = np.rint((ys - self.y_min) / self.res).astype(np.int32)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        out = np.ones(xs.shape, bool)
        out[ok] = self.outside[iy[ok], ix[ok]] & (self.field[iy[ok], ix[ok]] >= margin)
        return out

    def lookup(self, xs, ys, outside=1.0):
        """点群 (地図座標) の壁までの距離。格子外は outside を返す。"""
        ix = np.rint((xs - self.x_min) / self.res).astype(np.int32)
        iy = np.rint((ys - self.y_min) / self.res).astype(np.int32)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        out = np.full(xs.shape, outside, dtype=np.float32)
        out[ok] = self.field[iy[ok], ix[ok]]
        return out


class ScanMatcher:
    """
    距離場に対するスキャンの姿勢合わせ。

    search(pose0, pts) は、初期姿勢 pose0 (x, y, yaw) のまわりを
    粗→細 の格子探索で調べ、最良姿勢と適合度を返す。
    """

    def __init__(self, field, max_corr_m=0.25,
                 coarse_xy=0.12, coarse_yaw=0.06, coarse_steps=3,
                 fine_xy=0.03, fine_yaw=0.015, fine_steps=3):
        self.f = field
        self.max_corr = float(max_corr_m)
        self.coarse = (coarse_xy, coarse_yaw, coarse_steps)
        self.fine = (fine_xy, fine_yaw, fine_steps)

    # -----------------------------------------------------------------
    def cost(self, pose, pts):
        """点群を pose で地図座標へ移し、壁までの距離の二乗平均を返す。"""
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        mx = x + pts[:, 0] * c - pts[:, 1] * s
        my = y + pts[:, 0] * s + pts[:, 1] * c
        d = self.f.lookup(mx, my)
        # 外れ値 (他車や未モデルの物体) に引っ張られないよう頭打ちにする
        d = np.minimum(d, self.max_corr)
        return float(np.mean(d * d))

    def drop_beyond(self, pose, pts, margin=0.25):
        """pose に置いたとき外周の壁の外 (壁から margin 以上) に落ちる点を除いた点群を返す。"""
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        return pts[~self.f.beyond(x + pts[:, 0] * c - pts[:, 1] * s, y + pts[:, 0] * s + pts[:, 1] * c, margin)]

    def inlier_ratio(self, pose, pts, tol=0.10):
        """pose に置いたとき、壁から tol 以内に乗る点の割合 (地図に無い物が多くても、壁の点が合っていれば高い)。"""
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        d = self.f.lookup(x + pts[:, 0] * c - pts[:, 1] * s, y + pts[:, 0] * s + pts[:, 1] * c)
        return float(np.mean(d < tol))

    def along_gain(self, pose, pts, cost0, step=0.12):
        """pose を進行方向へ ±step ずらしたときのコストの増え (小さい側)。小さい = 前後が決まらない (通路で正面の壁が少ない)。"""
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        return min(self.cost((x + k * c, y + k * s, th), pts) for k in (-step, step)) - cost0

    def _grid(self, pose0, pts, dxy, dyaw, steps):
        """
        (dx, dy, dyaw) の格子を **まとめて** 評価する。

        素直に三重ループで 1 姿勢ずつ評価すると 343 姿勢 x 132 点で 80ms 掛かり、
        Jetson では割に合わない。回転はヨー候補ごとに 1 回だけ行い、平行移動は
        ブロードキャストで一括にすると、同じ探索が numpy 数回で済む。
        """
        x0, y0, th0 = pose0
        ks = np.arange(-steps, steps + 1)
        xs = x0 + ks * dxy                      # (S,)
        ys = y0 + ks * dxy                      # (S,)
        best, best_c = pose0, float('inf')
        for k in ks:
            th = th0 + k * dyaw
            c, s = math.cos(th), math.sin(th)
            rx = pts[:, 0] * c - pts[:, 1] * s   # (N,)
            ry = pts[:, 0] * s + pts[:, 1] * c
            mx = rx[None, None, :] + xs[:, None, None]     # (S,1,N)
            my = ry[None, None, :] + ys[None, :, None]     # (1,S,N)
            mx, my = np.broadcast_arrays(mx, my)
            d = self.f.lookup(mx.ravel(), my.ravel()).reshape(mx.shape)
            np.minimum(d, self.max_corr, out=d)
            cost = np.mean(d * d, axis=2)                   # (S,S)
            i, j = np.unravel_index(int(np.argmin(cost)), cost.shape)
            if cost[i, j] < best_c:
                best_c = float(cost[i, j])
                best = (float(xs[i]), float(ys[j]), float(th))
        return best, best_c

    def search(self, pose0, pts):
        """
        戻り値: (pose, cost, fit)
          fit は 0..1 の適合度。1 に近いほど点が壁に乗っている。
        """
        if pts.shape[0] < 20:
            return pose0, float('inf'), 0.0
        p, c = self._grid(pose0, pts, *self.coarse)
        p, c = self._grid(p, pts, *self.fine)
        # 適合度: 平均残差を最大対応距離で正規化して反転
        rms = math.sqrt(c)
        fit = max(0.0, 1.0 - rms / self.max_corr)
        return p, c, fit

    def search_wide(self, pose0, pts, pts_fine=None, radius_m=2.0, dxy=0.15,
                    yaw_range=0.35, dyaw=0.07, topk=4, n_refine=15,
                    min_sep_m=0.3):
        """
        自己位置を見失ったときの広域探索 (再位置決め)。

        search() の届く範囲は ±0.45 m ほどしかなく、他車に押されて一気に
        1 m 以上ずれると二度と戻れない (2026-09-28 sim: 押された後 700 s
        ずれたまま逆走)。ここでは pose0 のまわり ±radius_m・±yaw_range を
        粗い格子で調べ、ヨーごとの上位 topk を search() で詰める。

        戻り値: 互いに min_sep_m 以上離れた候補 [(pose, cost, fit), ...]
                (cost の小さい順)。採否 (一意か) は呼び出し側が決める。
        点は粗い格子用に間引いた pts と、詰める用の pts_fine を分けられる。
        """
        if pts.shape[0] < 10:
            return []
        pts_fine = pts if pts_fine is None else pts_fine
        x0, y0, th0 = pose0
        ks = np.arange(-int(round(radius_m / dxy)), int(round(radius_m / dxy)) + 1)
        xs = x0 + ks * dxy
        ys = y0 + ks * dxy
        kyaw = int(round(yaw_range / dyaw))
        cand = []
        for k in range(-kyaw, kyaw + 1):
            th = th0 + k * dyaw
            c, s = math.cos(th), math.sin(th)
            rx = pts[:, 0] * c - pts[:, 1] * s
            ry = pts[:, 0] * s + pts[:, 1] * c
            mx, my = np.broadcast_arrays(rx[None, None, :] + xs[:, None, None],
                                         ry[None, None, :] + ys[None, :, None])
            d = self.f.lookup(mx.ravel(), my.ravel()).reshape(mx.shape)
            np.minimum(d, self.max_corr, out=d)
            cost = np.mean(d * d, axis=2)
            n = min(topk, cost.size - 1)
            for f in np.argpartition(cost, n, axis=None)[:n]:
                i, j = np.unravel_index(int(f), cost.shape)
                cand.append((float(cost[i, j]), float(xs[i]), float(ys[j]), float(th)))
        cand.sort()
        out = []
        for _, x, y, th in cand[:n_refine]:
            p, c, fit = self.search((x, y, th), pts_fine)
            if all(math.hypot(p[0] - q[0][0], p[1] - q[0][1]) > min_sep_m
                   for q in out):
                out.append((p, c, fit))
        out.sort(key=lambda r: r[1])
        return out


def scan_to_points(angles, ranges, range_max, min_range=0.05, stride=4,
                   origin_x=0.0, origin_y=0.0, mount_yaw=0.0):
    """
    LaserScan → 車体座標 (base_link) の点群 (無効値と最大距離を落とす)。

    min_range には LaserScan.range_min を渡すこと (UST-20LX は 0.06m)。
    下限未満の値は反射が返らなかった印なので、残すと機体の直近に
    幻の点が並び、地図照合が引っ張られる。

    LiDAR は実機では車体前方にマウントするので、センサ座標のままだと
    地図との照合が取付オフセットぶんずれる。origin_* / mount_yaw で
    base_link へ剛体変換してから返す (既定 0 = 車体中心マウント)。
    """
    a = np.asarray(angles, dtype=float)[::stride]
    r = np.asarray(ranges, dtype=float)[::stride]
    ok = np.isfinite(r) & (r > min_range) & (r < range_max - 1e-3)
    a, r = a[ok] + mount_yaw, r[ok]
    return np.stack([origin_x + r * np.cos(a),
                     origin_y + r * np.sin(a)], axis=1)
