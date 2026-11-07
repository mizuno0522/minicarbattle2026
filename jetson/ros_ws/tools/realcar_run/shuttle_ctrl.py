"""往復 (5 m → 180 度ターン → 5 m → 180 度ターン → 出発点) の道・速度計画・制御 (2026-11-05)。ROS なしで試せるように分けた。
座標は出発時の車 (LiDAR) が原点・x 前・y 左。向きは出発時から (rad、+ 左)。"""
import math
import numpy as np

CURV_PER_STEER = 1.39      # 舵 1.0 で曲率 1.39 1/m (10/28 舵いっぱい半径 0.72 m、低速)
OFF, GAIN = 0.045, 7.5     # スロットル → 速度の目安 (11/5 広い場所: 0.13→0.6、0.19→1.2 m/s)


def make_path(L=5.0, R=1.0, turn='right', ds=0.02):
    sg = -1.0 if turn == 'right' else 1.0           # 右ターンなら y の負の側へ
    pts = []
    def straight(x0, y0, h, length):
        n = max(2, int(round(length / ds)))
        for i in range(n): pts.append((x0 + math.cos(h) * length * i / n, y0 + math.sin(h) * length * i / n, h, 0.0, 0))
    def arc(cx, cy, h0):
        n = int(round(math.pi * R / ds))
        for i in range(n):
            h = h0 + sg * math.pi * i / n
            # 中心から車へのベクトルは進む向きから -sg*90 度
            pts.append((cx + R * math.cos(h - sg * math.pi / 2), cy + R * math.sin(h - sg * math.pi / 2), h, sg / R, 1))
    straight(0.0, 0.0, 0.0, L)
    arc(L, sg * R, 0.0)
    straight(L, 2 * sg * R, sg * math.pi, L)
    arc(0.0, sg * R, sg * math.pi)
    pts.append((0.0, 0.0, sg * 2 * math.pi, 0.0, 0))
    P = np.array(pts)
    s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])))])
    return dict(x=P[:, 0], y=P[:, 1], h=P[:, 2], k=P[:, 3], arc=P[:, 4].astype(bool), s=s, L=L, R=R, turn=turn)


def speed_profile(path, v_set, ay_max, a_dec, a_acc=1.5, v_end=0.0):
    """道の各点の目標速度: 直線 v_set、ターン sqrt(ay·R)、手前はブレーキで出せる減速から逆算、終点で 0"""
    k = np.abs(path['k']); s = path['s']
    v = np.full(s.size, v_set)
    with np.errstate(divide='ignore'): v = np.minimum(v, np.where(k > 0, np.sqrt(ay_max / np.maximum(k, 1e-6)), v_set))
    v[-1] = v_end
    for i in range(s.size - 2, -1, -1):              # 後ろから: 減速で間に合う速度
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * a_dec * (s[i + 1] - s[i])))
    v0 = 0.3                                          # 前から: 加速の上限 (発進は 0.3 m/s から)
    v[0] = min(v[0], v0)
    for i in range(1, s.size):
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * a_acc * (s[i] - s[i - 1])))
    return v


class Controller:
    def __init__(self, path, vref, trim=0.0, max_thr=0.3, kp=0.05, ki=0.05):   # 11/5 20:08: 0.15 では照合の速度の揺れを追って 0.43〜0.68 m/s・スロットル 0.12〜0.21 で振れた
        self.p = path; self.vref = vref; self.trim = trim; self.max_thr = max_thr; self.kp = kp; self.ki = ki
        self.i_near = 0; self.integ = 0.0; self.t_neg = 0.0; self.t_neutral = 0.0
        self.cte = 0.0; self.s = 0.0; self.v_ref = 0.0; self.blind = False

    def nearest(self, x, y):
        lo = max(0, self.i_near - 25); hi = min(self.p['s'].size, self.i_near + 100)   # 前へ 2 m・後ろ 0.5 m の窓
        d = np.hypot(self.p['x'][lo:hi] - x, self.p['y'][lo:hi] - y); i = lo + int(np.argmin(d))
        self.i_near = max(self.i_near, i) if i >= self.i_near - 5 else self.i_near
        i = self.i_near; h = self.p['h'][i]
        self.cte = -(x - self.p['x'][i]) * math.sin(h) + (y - self.p['y'][i]) * math.cos(h)   # 左が +
        self.s = self.p['s'][i]
        return i

    def step(self, x, y, yaw, v, dt):
        """返り値 (throttle, steer)。v は実速度 (LiDAR)"""
        i = self.nearest(x, y)
        Ld = min(1.5, max(0.5, 0.4 + 0.35 * v))
        j = int(np.searchsorted(self.p['s'], self.p['s'][i] + Ld)); j = min(j, self.p['s'].size - 1)
        dx, dy = self.p['x'][j] - x, self.p['y'][j] - y
        lx = math.cos(yaw) * dx + math.sin(yaw) * dy; ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
        alpha = math.atan2(ly, lx); Ld_act = max(0.3, math.hypot(lx, ly))
        curv = 2 * math.sin(alpha) / Ld_act
        steer = max(-1.0, min(1.0, self.trim + curv / CURV_PER_STEER))
        # 速度: 少し先 (0.15 s 分) の目標で、遅れを見込む
        jv = int(np.searchsorted(self.p['s'], self.p['s'][i] + 0.15 * v)); jv = min(jv, self.p['s'].size - 1)
        vr = float(self.vref[jv]); self.v_ref = vr
        if self.t_neutral > 0:                          # ブレーキ 1.0 s 続いたあとは中立のまま
            self.t_neutral -= dt; thr = 0.0
        elif v > vr + 0.3 and v > 0.3 and not self.blind:   # ブレーキ (11/5: +0.12 では速度の見積もりの跳ねで強くブレーキした)
            thr = -min(0.8, 0.35 + 1.2 * (v - vr)); self.integ = 0.0
        elif v > vr + 0.05 and not self.blind:
            thr = 0.0                                   # 少しの超過は惰行
        elif vr < 0.05:
            thr = 0.0; self.integ = 0.0                 # 止まる目標なら中立 (止まった後に負を出し続けない)
        else:
            e = vr - v; self.integ = max(-0.05, min(0.08, self.integ + self.ki * e * dt))
            thr = max(0.0, min(self.max_thr, OFF + vr / GAIN + self.kp * e + self.integ))
            if self.blind: thr = min(thr, OFF + vr / GAIN)   # 照合が合わない間は目安値まで (11/5: 遅いと思い込み上限まで上げて 1.2 m/s)
        if thr < 0:
            self.t_neg += dt
            if self.t_neg > 1.0: thr = 0.0; self.t_neutral = 9.9   # 1 s ブレーキしたら中立のまま (再びマイナスは 2 度押しで後退)
        else: self.t_neg = 0.0
        if v < 0.08 and thr < 0: thr = 0.0              # 止まっていたらブレーキを掛けない (後退に入らない)
        return thr, steer

    def done(self):
        return self.s >= self.p['s'][-1] - 0.05 or (self.p['s'][-1] - self.s < 1.0 and self.v_ref < 0.05)
