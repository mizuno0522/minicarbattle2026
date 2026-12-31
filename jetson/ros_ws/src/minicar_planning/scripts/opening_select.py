"""近道の開口に止まった車がいる時、どの線を走るかを決める (ROS 非依存)。
いつもの線 → 開口の中で寄せた線 → 外周 の順。止まった物だけを見る: 同じ場所 (same_m 以内) に、min_hits 回の走査・min_span_s 秒以上続けて写った点。
走り抜けている車は場所が変わるので数えない。分かれ道の手前 commit_m で決めたら、開口を抜けるまで変えない"""
import math
import numpy as np


def body_clearance(line, heading, pts, length=0.40, width=0.19, rear=0.095):
    """線の上を車体が動いた時の、点までの最小のすき間 [m] (重なれば負)。line は後ろ車軸の中心"""
    if len(pts) == 0 or len(line) == 0:
        return 9.0
    d = np.asarray(pts)[None, :, :] - np.asarray(line)[:, None, :]
    c, s = np.cos(heading)[:, None], np.sin(heading)[:, None]
    u = np.abs(d[..., 0] * c + d[..., 1] * s - (length / 2 - rear)) - length / 2
    v = np.abs(-d[..., 0] * s + d[..., 1] * c) - width / 2
    return float(np.where((u > 0) & (v > 0), np.hypot(u, v), np.maximum(u, v)).min())


class OpeningSelect:

    def __init__(self, box, need_m=0.15, same_m=0.12, min_hits=3, min_span_s=0.30, keep_s=1.5, depth_m=0.40, move_m=0.10):
        self.box = box                    # 見る範囲 (x0,y0,x1,y1)
        self.need, self.same, self.hits, self.span, self.keep, self.depth = need_m, same_m, min_hits, min_span_s, keep_s, depth_m
        self.move = move_m
        self.lines = {}                   # 名前 → (点, 向き)。入れた順が優先の順
        self.scans = []                   # (時刻, 点)

    def add_line(self, name, pts):
        """開口の前後だけを切り出して渡す"""
        p = np.asarray(pts, float)
        d = np.gradient(p, axis=0)
        self.lines[name] = (p, np.arctan2(d[:, 1], d[:, 0]))

    def reset(self):
        self.scans = []

    def observe(self, t, pts, sensor):
        """1 回の走査の「地図の壁ではない点」(地図の座標) と、測った場所"""
        p = np.asarray(pts, float).reshape(-1, 2)
        x0, y0, x1, y1 = self.box
        p = p[(p[:, 0] > x0) & (p[:, 0] < x1) & (p[:, 1] > y0) & (p[:, 1] < y1)]
        self.scans = [q for q in self.scans if t - q[0] <= self.keep] + [(t, p, np.asarray(sensor, float))]

    def static_points(self):
        if not self.scans or len(self.scans[-1][1]) == 0:
            return np.zeros((0, 2))
        t, p, o = self.scans[-1]
        n = np.ones(len(p), int)
        first = np.full(len(p), t)
        alive = np.ones(len(p), bool)
        for tq, q, _ in reversed(self.scans[:-1]):       # 新しい方から、途切れずに見えていた回数
            near = np.zeros(len(p), bool) if len(q) == 0 else (np.hypot(p[:, None, 0] - q[None, :, 0], p[:, None, 1] - q[None, :, 1]).min(1) < self.same)
            alive &= near
            n[alive] += 1
            first[alive] = tq
        ok = (n >= self.hits) & (t - first >= self.span)
        old = [q for tq, q, _ in self.scans if t - tq >= self.span and len(q)]
        if old and ok.any():                             # 車体は長いので、走っていても点は重なる。まわりの点の中心が動いていれば外す
            q = old[-1]
            for i in np.flatnonzero(ok):
                a = p[np.hypot(p[:, 0] - p[i, 0], p[:, 1] - p[i, 1]) < 0.35]
                b = q[np.hypot(q[:, 0] - p[i, 0], q[:, 1] - p[i, 1]) < 0.35]
                if len(b) == 0 or math.hypot(*(a.mean(0) - b.mean(0))) > self.move:
                    ok[i] = False
        p = p[ok]
        if len(p) == 0:
            return p
        r = p - o                                        # 見えない奥側へ、車の厚みぶん伸ばす
        r /= np.maximum(1e-6, np.hypot(r[:, 0], r[:, 1]))[:, None]
        return np.concatenate([p + r * k * self.depth for k in (0.0, 0.25, 0.5, 0.75, 1.0)])

    def choose(self, current):
        """(線の名前, すき間の一覧)。どれも通れなければ None = 外周へ。今の線が通れるうちは変えない"""
        q = self.static_points()
        c = {k: body_clearance(l, h, q) for k, (l, h) in self.lines.items()}
        if c.get(current, -1.0) >= self.need:
            return current, c
        first = next(iter(self.lines))
        if c[first] >= self.need:
            return first, c
        best = max(c, key=c.get)
        return (best if c[best] >= self.need else None), c
