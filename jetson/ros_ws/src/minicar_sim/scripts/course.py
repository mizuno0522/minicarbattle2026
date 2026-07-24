#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
シミュレータ用のコース定義。

レギュレーション資料 p.24 の寸法図をもとにした簡易コース。
実寸を厳密に再現したものではなく、
  - 直線と曲線が混在する周回路
  - ギミック区間が周回進捗上の決まった位置にある
という 2 点だけを満たす検証用モデル。

コースは「中心線ポリライン + 走行路幅」で表現する。
壁は中心線から左右に半幅ずらしたポリラインとして生成する。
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


def _arc(cx, cy, r, a0, a1, n=14):
    a = np.linspace(a0, a1, n)
    return np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])


def _dedup(points, tol=1e-6):
    """連続する重複点を取り除く。区間の継ぎ目で端点が重なるため。"""
    out = [points[0]]
    for p in points[1:]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > tol:
            out.append(p)
    return np.asarray(out)


def default_course():
    """
    簡易オーバル + シケインの周回路。

    始点 (2.0, 0.0) は左下コーナーの出口と一致させてある。
    ここがずれていると閉じる際に逆向きの線分が重なり、
    レイキャストが手前の壁を誤検出する。
    """
    pts = []

    # 下側直線 (スタート/ゴール → 右へ)
    pts.append(np.column_stack([np.linspace(2.0, 6.0, 16), np.zeros(16)]))
    # 右下コーナー   → (7.5, 1.5)
    pts.append(_arc(6.0, 1.5, 1.5, -math.pi / 2, 0.0))
    # 右側直線       → (7.5, 4.0)
    pts.append(np.column_stack([np.full(12, 7.5), np.linspace(1.5, 4.0, 12)]))
    # 右上コーナー   → (6.0, 5.5)
    pts.append(_arc(6.0, 4.0, 1.5, 0.0, math.pi / 2))
    # 上側直線 (左へ) — 途中にシケイン。両端では sin=0 なので y=5.5 に戻る
    x = np.linspace(6.0, 2.0, 24)
    y = 5.5 + 0.35 * np.sin(np.linspace(0, 2 * math.pi, 24))
    pts.append(np.column_stack([x, y]))
    # 左上コーナー   → (0.5, 4.0)
    pts.append(_arc(2.0, 4.0, 1.5, math.pi / 2, math.pi))
    # 左側直線       → (0.5, 1.5)
    pts.append(np.column_stack([np.full(12, 0.5), np.linspace(4.0, 1.5, 12)]))
    # 左下コーナー   → (2.0, 0.0) = 始点
    pts.append(_arc(2.0, 1.5, 1.5, math.pi, 1.5 * math.pi))

    center = _dedup(np.vstack(pts))
    # 始点に戻して閉じる
    center = np.vstack([center, center[0]])

    # 周回進捗上のギミック配置 (試走で実測したら差し替える)
    gimmicks = [
        ('TUNNEL', 0.08, 0.16),
        ('LIGHT_DISTURB', 0.22, 0.30),
        ('MU_LOW', 0.36, 0.44),
        ('ROUGH', 0.50, 0.56),
        ('ARROW_GATE', 0.62, 0.68),
        ('NARROW', 0.68, 0.76),
        ('SLOPE', 0.82, 0.88),
    ]
    return Course(center, width_m=0.60, gimmicks=gimmicks)
