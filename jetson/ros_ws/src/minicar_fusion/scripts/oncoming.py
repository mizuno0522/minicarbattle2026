#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
向かってくる車を、地図の壁ではない塊の動きで見つける (ROS 非依存、決勝用)。

前の方法 (mppi_controller の _cb_scan_onc) は、前方の一番近い距離が 0.35 秒の間に 6 回縮むのを待つ。
A1M8 は 1 秒に約 7 回しか測らないので、一度も働かない。ここでは塊を地図の上で追うので、自分が動いた分は
差し引かれていて、scans 回 (3 回 = 約 0.28 秒) で決められる。
"""
import math

import numpy as np


def clusters(pts, gap=0.20, max_size=0.65, min_pts=2):
    """角度の順に並んだ点を、すき間 gap で区切った塊の中心。車より大きい塊 (壁) は捨てる。"""
    if len(pts) == 0:
        return np.zeros((0, 2))
    cut = np.flatnonzero(np.hypot(*np.diff(pts, axis=0).T) > gap) + 1
    out = []
    for q in np.split(pts, cut):
        if len(q) >= min_pts and np.hypot(*(q.max(0) - q.min(0))) <= max_size:
            out.append(0.5 * (q.max(0) + q.min(0)))
    return np.array(out).reshape(-1, 2)


class OncomingDetector:

    def __init__(self, scans=3, min_speed=1.0, max_speed=5.0, speed_tol=1.2, cone_rad=0.7,
                 wall_tol_m=0.15, wall_tol_per_m=0.04, range_m=4.5, max_dt=0.30, front_rad=1.2):
        self.n = max(2, int(scans))
        self.v_min, self.v_max, self.v_tol = min_speed, max_speed, speed_tol
        self.cone = cone_rad
        self.tol0, self.tol1 = wall_tol_m, wall_tol_per_m
        self.range = range_m
        self.max_dt = max_dt
        self.front = front_rad         # 車の正面からこの角度まで (後ろから追いつく車は数えない)
        self.hist = []                 # [(時刻, 塊の中心)]

    def reset(self):
        self.hist = []

    def on_scan(self, t, angles, ranges, sensor, wall_dist, heading):
        """angles は地図での向き、sensor は地図での LiDAR の位置、wall_dist(x, y) は地図の壁までの距離。
        向かってくる塊があれば (距離, 近づく速さ, 地図での向き)、無ければ None。"""
        r = np.asarray(ranges, float)
        ok = np.isfinite(r) & (r > 0.05) & (r < self.range)
        r, a = r[ok], np.asarray(angles, float)[ok]
        p = np.c_[sensor[0] + r * np.cos(a), sensor[1] + r * np.sin(a)]
        if len(p):
            p = p[np.asarray(wall_dist(p[:, 0], p[:, 1])) > self.tol0 + self.tol1 * r]
        c = clusters(p)
        if self.hist and not 0.0 < t - self.hist[-1][0] <= self.max_dt:
            self.hist = []
        self.hist = (self.hist + [(t, c)])[-self.n:]
        if len(self.hist) < self.n:
            return None
        best = None
        for q in c:
            b = math.atan2(q[1] - sensor[1], q[0] - sensor[0]) - heading
            if abs(math.atan2(math.sin(b), math.cos(b))) > self.front:
                continue
            hit = self._track(q, sensor)
            if hit is not None and (best is None or hit[0] < best[0]):
                best = hit
        return best

    def _track(self, q, sensor):
        """今の塊 q を過去へたどり、同じ速さで向かってきていれば (距離, 速さ, 向き)。"""
        chain, vel = [(self.hist[-1][0], q)], None
        for t, c in reversed(self.hist[:-1]):
            if len(c) == 0:
                return None
            t1, q1 = chain[-1]
            dt = t1 - t
            want = q1 if vel is None else q1 - vel * dt
            lim = self.v_max * dt if vel is None else self.v_tol * dt + 0.05
            d = np.hypot(c[:, 0] - want[0], c[:, 1] - want[1])
            if vel is None:            # 最初の 1 歩は、向かってきたと言える候補の中で一番近いもの
                to = np.asarray(sensor) - q1
                to = to / max(1e-6, np.hypot(*to))
                d = np.where((q1 - c) @ to > self.v_min * dt * 0.7, d, np.inf)
            k = int(np.argmin(d))
            if d[k] > lim:
                return None
            vel = (q1 - c[k]) / dt
            chain.append((t, c[k]))
        v = (chain[0][1] - chain[-1][1]) / (chain[0][0] - chain[-1][0])
        to = np.asarray(sensor) - q
        dist = float(np.hypot(*to))
        toward = float(v @ to) / max(1e-6, dist)
        speed = float(np.hypot(*v))
        if toward < self.v_min or speed > self.v_max or toward < speed * math.cos(self.cone):
            return None
        return dist, toward, math.atan2(-to[1], -to[0])
