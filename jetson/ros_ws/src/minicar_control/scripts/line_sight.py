#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
これから走る線に沿った見通し (ROS 非依存)。

車の正面へまっすぐ見ると、線が曲がって避ける壁でも減速する。11/8 予選の記録では、走行中の 84 % で
この見通しが速さの上限を決めていた。そこで、線の左右 half_m に入った LiDAR の点までの距離を線に沿って測る。
点は地図の壁でも数える: 位置がずれると、避けたはずの壁が線の上に現れるため。
"""

import math

import numpy as np


def shift_points(pts, v, wz, dt):
    """測った時の車体座標の点を、dt 秒後の車体座標へ移す (速さ v・回る速さ wz は一定とみなす。dt < 0 なら戻す)。"""
    a = wz * dt
    d = v * dt
    dx, dy = d * math.cos(0.5 * a), d * math.sin(0.5 * a)
    c, s = math.cos(a), math.sin(a)
    x, y = pts[:, 0] - dx, pts[:, 1] - dy
    return np.stack([x * c + y * s, -x * s + y * c], axis=1)


def line_sight(ref, pts, half_m=0.15, max_m=4.1, step=0.05, join_m=1.0, skip_m=0.25, min_pts=2):
    """
    車から線に沿って進めるとき、最初に点が左右 half_m に入る所までの距離 [m]。

    ref は車体座標の参照線 (先頭が車の最寄り)。車は線から外れていることがあるので、join_m かけて線へ寄る道で見る。
    skip_m (車の半分の長さ) より手前は数えない: 車のすぐ横の壁は、行く手をふさがない。
    何も無ければ、max_m と参照線の長さの短い方。
    """
    ref = np.asarray(ref, float)
    seg = np.hypot(*np.diff(ref, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    reach = min(float(max_m), float(cum[-1]))
    s = np.arange(skip_m, reach + 1e-9, step)
    if s.size == 0:
        return reach
    pts = np.asarray(pts, float).reshape(-1, 2)
    pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < reach + half_m]
    if len(pts) < min_pts:
        return reach
    f = np.clip(1.0 - s / max(1e-3, join_m), 0.0, 1.0)
    cx = np.interp(s, cum, ref[:, 0]) - ref[0, 0] * f
    cy = np.interp(s, cum, ref[:, 1]) - ref[0, 1] * f
    hit = ((cx[:, None] - pts[None, :, 0]) ** 2 + (cy[:, None] - pts[None, :, 1]) ** 2 < half_m ** 2).sum(axis=1) >= min_pts
    return float(s[int(np.argmax(hit))]) if hit.any() else reach
