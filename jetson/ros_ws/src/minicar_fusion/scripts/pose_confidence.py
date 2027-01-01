#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
「自己位置が怪しいか」の判定 (ROS 非依存)。

照合の点数 (適合度) では、直線で前後にずれても左右の壁に合うので気づけない。11/8 予選 8 走行の記録では、
40 cm を超えるずれのうち、点数 0.55 未満で見つかったのは 7 % だけだった。そこで「最後に確かめてから、
どれだけ進んだか」で決める。

  確かめた: 照合で前後まで決まり (along_gain)、直しが confirm_corr_m 未満
  怪しい  : 確かめてから進んだ距離 × 速さの誤差 > err_limit_m
            または、前後が決まる照合の直しが big_corr_m 以上 (次に確かめるまで)
            または、一度も確かめていない・再位置決めで飛んだ直後
            または、前の景色が地図と違う (view_mismatch の割合が view_bad_ratio を超えた)

✎ 2027-01-02: 予選の記録で「確か」なのに 30 cm を超えてずれていた場面を調べ、3 つ直した。
  (1) 前後の決まりやすさの合格点 0.0005 → 0.001  (2) 前の景色の食い違い  (3) 速さの誤差の見込み 0.14 → 0.25
  (確かめてから 0.75〜1.07 m 進むと、20 回に 1 回は 37 cm 以上ずれていた。平均の誤差では見込みが甘い)
"""

import math

import numpy as np


def view_mismatch(walls, px, py, yaw, angles, ranges, tol_m=0.20, half_fov=math.radians(40.0),
                  max_range=3.8, step=math.radians(1.0)):
    """
    前方の光の線のうち、地図から計算した距離と tol_m を超えて違うものの割合と、数えた本数。

    walls は (x1, y1, x2, y2) の並び。px, py, yaw は測った時の LiDAR の位置と車の向き、angles は車の前を 0 とした角度。
    地図の壁が max_range より近く、LiDAR の値も返っている線だけを数える。
    """
    a = np.arctan2(np.sin(angles), np.cos(angles))
    inc = abs(float(angles[1] - angles[0])) if len(angles) > 1 else step
    n = max(1, int(round(step / max(1e-6, inc))))
    i = np.nonzero(np.abs(a) <= half_fov)[0]
    i = i[i % n == 0]
    r = np.asarray(ranges, float)[i]
    ok = np.isfinite(r) & (r > 0.06)
    i, r = i[ok], r[ok]
    if len(i) == 0:
        return 0.0, 0
    th = yaw + a[i]
    dx, dy = np.cos(th)[:, None], np.sin(th)[:, None]
    p, e = walls[:, :2], walls[:, 2:] - walls[:, :2]
    den = dx * e[:, 1] - dy * e[:, 0]
    hit = np.abs(den) > 1e-9
    den = np.where(hit, den, 1.0)
    qx, qy = p[:, 0] - px, p[:, 1] - py
    t = (qx * e[:, 1] - qy * e[:, 0]) / den
    u = (qx * dy - qy * dx) / den
    want = np.where(hit & (t > 0) & (u >= 0) & (u <= 1), t, np.inf).min(axis=1)
    near = want < max_range
    m = int(near.sum())
    return (float((np.abs(want[near] - r[near]) > tol_m).mean()), m) if m else (0.0, 0)


class PoseConfidence:

    def __init__(self, speed_err=0.25, err_limit_m=0.15, confirm_corr_m=0.10,
                 big_corr_m=0.20, min_fit=0.55, min_gain=0.001,
                 view_bad_ratio=0.30, view_min_rays=10):
        self.reach = float(err_limit_m) / max(1e-3, float(speed_err))   # 確かめてから、ここまでは信じる [m]
        self.confirm_corr = float(confirm_corr_m)
        self.big_corr = float(big_corr_m)
        self.min_fit = float(min_fit)
        self.min_gain = float(min_gain)             # 確かめたことにする合格点
        self.doubt_gain = min(0.0005, self.min_gain)  # 大きな直しを「怪しい」と数える合格点。min_gain と一緒に上げると見張りが弱くなる
        self.view_bad = float(view_bad_ratio)       # 0 = 景色の食い違いを使わない
        self.view_min = int(view_min_rays)
        self._at = None                 # 最後に確かめたときの走行距離

    def lose(self):
        """確かめた記録を捨てる (置き直した・再位置決めで飛んだ)。"""
        self._at = None

    def on_match(self, fit, along_gain, corr_m, distance):
        """照合 1 回の結果。corr_m は直しの大きさ (横だけに絞る前)。"""
        if fit < self.min_fit or along_gain < self.doubt_gain:
            return                      # 前後は決まっていない = 何も確かめていない
        if corr_m >= self.big_corr:
            self.lose()
        elif corr_m < self.confirm_corr and along_gain >= self.min_gain:
            self._at = float(distance)

    def on_view(self, ratio, rays):
        """前の景色の食い違い (view_mismatch)。同じ回に「確かめた」と出ていても、こちらを優先するので on_match の後に呼ぶ。"""
        if self.view_bad > 0.0 and rays >= self.view_min and ratio > self.view_bad:
            self.lose()

    def sure(self, distance):
        return self._at is not None and abs(float(distance) - self._at) <= self.reach
