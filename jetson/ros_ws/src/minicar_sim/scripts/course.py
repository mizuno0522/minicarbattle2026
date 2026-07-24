#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
シミュレータ用のコース定義。

レギュレーション資料 p.21(コース概要) / p.24(寸法図) の形状を再現した
サーペンタイン(蛇行)コース。外周は八角形で、右辺にトンネル(①)とグラス(④)、
上辺中央に矢印信号(⑥)・狭い道(⑤)、左辺に でこぼこ道(⑦)・ライトかく乱(③)、
中央に坂道ショートカット(②)、下辺中央にスタートと駐車枠 P1/P2/P3(⑧) を配置する。

走行方向は p.21 の矢印に合わせて:
  スタート(下中央) → 右へ → 右辺を上へ(①→④) → 上辺を左へ(⑥⑤) →
  左辺を下へ(⑦) → 中央レーンを右へ(③→②) → 折り返して下段レーンを左へ →
  スタートへ戻る

寸法はレギュレーション図の比率に合わせた概略値(単位 m)。壁レベルの厳密再現では
なく、形状・特徴配置・走行順序を一致させた検証用モデル。
コースは「中心線ポリライン + 走行路幅」で表し、壁は中心線から左右に
半幅ずらしたポリラインとして生成する。
"""

import math

import numpy as np


class Course:
    """中心線ポリラインで表したコース。"""

    def __init__(self, centerline, width_m=0.60, gimmicks=None):
        self.center = np.asarray(centerline, dtype=np.float64)
        self.width = float(width_m)
        self.half = self.width / 2.0
        self.gimmicks = gimmicks or []

        seg = np.diff(self.center, axis=0)
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        self.cum_len = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.total_length = float(self.cum_len[-1])

        self.left_wall, self.right_wall = self._build_walls()

    # -----------------------------------------------------------------
    def _build_walls(self):
        n = len(self.center)
        left = np.zeros_like(self.center)
        right = np.zeros_like(self.center)
        for i in range(n):
            if i == 0:
                d = self.center[1] - self.center[0]
            elif i == n - 1:
                d = self.center[-1] - self.center[-2]
            else:
                d = self.center[i + 1] - self.center[i - 1]
            norm = math.hypot(d[0], d[1])
            if norm < 1e-9:
                nx, ny = 0.0, 0.0
            else:
                nx, ny = -d[1] / norm, d[0] / norm    # 左法線
            left[i] = self.center[i] + self.half * np.array([nx, ny])
            right[i] = self.center[i] - self.half * np.array([nx, ny])
        return left, right

    # -----------------------------------------------------------------
    def wall_segments(self):
        """全ての壁線分を [(x1,y1,x2,y2), ...] で返す (レイキャスト用)。"""
        segs = []
        for wall in (self.left_wall, self.right_wall):
            for i in range(len(wall) - 1):
                segs.append((wall[i, 0], wall[i, 1],
                             wall[i + 1, 0], wall[i + 1, 1]))
        return np.asarray(segs, dtype=np.float64)

    # -----------------------------------------------------------------
    def nearest(self, x, y):
        """
        (弧長 s, 横偏差 d, 接線方位 psi) を返す。
        d は左が正。
        """
        p = np.array([x, y])
        a = self.center[:-1]
        b = self.center[1:]
        ab = b - a
        ab_len2 = np.sum(ab * ab, axis=1)
        ab_len2[ab_len2 < 1e-12] = 1e-12
        t = np.clip(np.sum((p - a) * ab, axis=1) / ab_len2, 0.0, 1.0)
        proj = a + t[:, None] * ab
        dist = np.hypot(proj[:, 0] - x, proj[:, 1] - y)
        i = int(np.argmin(dist))

        s = self.cum_len[i] + t[i] * self.seg_len[i]
        tangent = ab[i] / max(1e-9, math.hypot(ab[i, 0], ab[i, 1]))
        psi = math.atan2(tangent[1], tangent[0])
        # 左右の符号: 接線の左法線との内積
        nx, ny = -tangent[1], tangent[0]
        d = (x - proj[i, 0]) * nx + (y - proj[i, 1]) * ny
        return s, d, psi

    def progress(self, x, y):
        s, _, _ = self.nearest(x, y)
        return s / self.total_length

    def gimmick_at(self, s_ratio):
        """周回進捗 [0,1) に対応するギミック名を返す。無ければ None。"""
        for name, lo, hi in self.gimmicks:
            if lo <= s_ratio < hi:
                return name
        return None


def raycast(segs, ox, oy, angle, max_range):
    """
    線分群に対する 2D レイキャスト。最も近い交点までの距離を返す。
    ToF / 超音波センサの模擬に使う。ROS 非依存なので単体テストできる。
    """
    dx, dy = math.cos(angle), math.sin(angle)
    x1, y1, x2, y2 = segs[:, 0], segs[:, 1], segs[:, 2], segs[:, 3]
    ex, ey = x2 - x1, y2 - y1

    denom = dx * ey - dy * ex
    valid = np.abs(denom) > 1e-12
    if not np.any(valid):
        return max_range

    t = np.full(len(segs), np.inf)
    u = np.full(len(segs), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        t[valid] = (((x1 - ox) * ey - (y1 - oy) * ex) / denom)[valid]
        u[valid] = (((x1 - ox) * dy - (y1 - oy) * dx) / denom)[valid]

    hit = valid & (t > 0.0) & (u >= 0.0) & (u <= 1.0)
    if not np.any(hit):
        return max_range
    return float(min(max_range, np.min(t[hit])))


def _dedup(points, tol=1e-6):
    """連続する重複点を取り除く。区間の継ぎ目で端点が重なるため。"""
    out = [points[0]]
    for p in points[1:]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > tol:
            out.append(p)
    return np.asarray(out)


def _resample(poly, step=0.06):
    """ポリラインを等間隔にリサンプルして滑らかにする。"""
    poly = np.asarray(poly, dtype=np.float64)
    seg = np.diff(poly, axis=0)
    seglen = np.hypot(seg[:, 0], seg[:, 1])
    cum = np.concatenate([[0.0], np.cumsum(seglen)])
    total = cum[-1]
    s = np.arange(0.0, total, step)
    xs = np.interp(s, cum, poly[:, 0])
    ys = np.interp(s, cum, poly[:, 1])
    return np.column_stack([xs, ys])


# レギュレーション図の走行ラインを再現した中心線の折れ点 (m)。
# 原点は左下、x 右・y 上。footprint 約 10 x 5.6 m。
_WAYPOINTS = [
    (3.2, 0.66),    # ★ スタート/ゴール (下辺中央)、右へ
    (5.0, 0.66),
    (6.8, 0.66),
    (8.2, 0.64),
    (9.0, 0.90),    # 右下 八角コーナー
    (9.6, 1.50),
    (9.9, 2.20),    # ① トンネル (右辺を上へ)
    (9.95, 3.00),
    (9.9, 3.80),    # ④ 低μ/高μ路 (グラス)
    (9.6, 4.55),    # 右上 八角コーナー
    (9.0, 5.20),
    (8.1, 5.50),
    (6.8, 5.53),
    (5.5, 5.55),
    (4.6, 5.45),    # ⑥ 矢印信号 / ⑤ 狭い道 (上辺中央ゲート)
    (3.6, 5.52),    #    ⑤ 狭い道 (ゲート直後)
    (2.2, 5.53),
    (1.1, 5.38),
    (0.42, 4.95),   # 左上 八角コーナー
    (0.16, 4.25),
    (0.20, 3.55),   # 左辺を下へ
    (0.75, 3.20),   # ⑦ でこぼこ道 (青マット)
    (1.20, 3.05),
    (2.00, 3.08),   # 中央レーンへ、右へ
    (2.60, 3.05),   # ③ ライトかく乱ゾーン
    (4.20, 3.10),
    (5.80, 3.10),
    (6.90, 3.08),   # ② 坂道ショートカット (中央)
    (8.00, 3.05),
    (8.55, 2.55),   # 内側右で折り返し
    (8.15, 2.00),
    (7.00, 1.90),   # 下段レーンを左へ
    (5.40, 1.90),
    (3.55, 1.90),
    (3.15, 1.25),   # スタート枠へ下る (ループを閉じる)
    (3.2, 0.66),    # = スタート
]

# ギミック区間の代表位置 (m)。周回進捗の範囲は default_course で自動計算する。
_FEATURES = {
    'TUNNEL':        (9.9, 2.20),   # ①
    'MU_LOW':        (9.9, 3.80),   # ④
    'ARROW_GATE':    (4.6, 5.45),   # ⑥
    'NARROW':        (3.6, 5.52),   # ⑤
    'ROUGH':         (0.75, 3.20),  # ⑦ でこぼこ
    'LIGHT_DISTURB': (2.60, 3.05),  # ③
    'SLOPE':         (6.90, 3.08),  # ②
}

# 駐車枠 (⑧, 決勝のみ)。幅124 x 高さ50 cm、間隔180 cm、下辺中央にぶら下がる。
# (name, color, x0, y0, x1, y1)  ※メートル
PARKING_SLOTS = [
    ('P1', 'green', 2.50, 0.06, 3.74, 0.56),
    ('P2', 'red',   4.30, 0.06, 5.54, 0.56),
    ('P3', 'blue',  6.10, 0.06, 7.34, 0.56),
]


def default_course():
    """レギュレーション p.21/p.24 の形状を再現したサーペンタインコース。"""
    center = _resample(_dedup(np.asarray(_WAYPOINTS, dtype=np.float64)), step=0.06)

    course = Course(center, width_m=0.55, gimmicks=[])

    # 各ギミックの周回進捗範囲を、代表位置に最も近い中心線点から求める
    total = course.total_length
    window = 0.028   # 進捗 ±2.8% (≒ ±0.75m) を区間とする
    gims = []
    for name, (fx, fy) in _FEATURES.items():
        d2 = ((course.center[:, 0] - fx) ** 2 + (course.center[:, 1] - fy) ** 2)
        i = int(np.argmin(d2))
        s = course.cum_len[i] / total
        gims.append((name, max(0.0, s - window), min(1.0, s + window)))
    gims.sort(key=lambda g: g[1])
    course.gimmicks = gims
    course.slots = PARKING_SLOTS
    return course
