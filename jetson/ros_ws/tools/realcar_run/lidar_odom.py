"""LiDAR のスキャン照合で出発点からの位置 (x 前・y 左) を出す (2026-11-05、go_stop 用)。地図は使わない。
向きはジャイロの積分を使い、照合は平行移動だけを解く (回転も解くと加速中に向きが 2〜3 度ずれ、取り違えると向き +20 度を採用した)。
基準の点群は出発時のスキャンを出発時の座標で持ち、1 m 進むごとに今のスキャンに替える。
走行中に距離が変わらない光線 (床・自車) は外す (11/5 実機: LiDAR が左に下がり左 30〜90 度の 3.3〜5 m に床が写り、照合が「動いていない」側へ引かれた)。
人などの外れ値は近い順に 80% だけで解いて捨てる。照合が悪い・飛んだスキャンは ok=False で位置は前の値のまま。"""
import math
import numpy as np
from scipy.spatial import cKDTree


def icp_translation(tree, ref, Pw, t0, iters=20):
    """回転済みの点 Pw (出発時の座標の向き) を平行移動 t で ref に重ねる。返り値 t, 一致率, rms"""
    t = np.array(t0, float); frac = 0.0; rms = 9.9
    for it in range(iters):
        thr = 0.6 if it < 5 else (0.3 if it < 10 else 0.15)
        A = Pw + t
        d, idx = tree.query(A, distance_upper_bound=thr)
        m = np.isfinite(d); frac = m.mean() if m.size else 0.0
        if m.sum() < 30: return t, frac, 9.9
        dm = d[m]; keep = dm <= np.quantile(dm, 0.8)
        step = (ref[idx[m][keep]] - A[m][keep]).mean(0)
        t += step; rms = float(np.sqrt(np.mean(dm[keep] ** 2)))
        if abs(step[0]) + abs(step[1]) < 1e-4: break
    return t, frac, rms


class LidarOdom:
    KEY_EVERY = 1.0        # m: これだけ進んだら基準を替える
    MIN_FRAC = 0.45        # 一致率がこれ未満は照合失敗 (0.30 にすると取り違えた)
    MAX_RMS = 0.08         # m
    GATE_V = 1.6           # m/s: 1 スキャンの移動がこれを超える・0.05 m 以上後ろへ、は取り違え
    FIXED_LAG = 0.4        # s: この時間前の同じ光線と比べる
    FIXED_TOL = 0.04       # m: 距離がこれ以内しか変わらない光線は車に固定 (床・自車)
    FIXED_MIN_MOVE = 0.12  # m: その間にこれ以上進んだときだけ判定する

    A_MAX = 4.0                  # m/s²: 最後に合った速度からの加速の上限 (照合の取り違えを捨てる)
    V_WIN = 0.2                  # s: 速度を出す窓
    KEY_YAW = math.radians(20)   # 向きがこれだけ変わっても基準を替える (180 度ターン用)

    def __init__(self, gate_v=None, coast_s=0.0):
        if gate_v is not None: self.GATE_V = gate_v      # 速い走行 (shuttle_run) では上げる
        self.coast_s = coast_s                           # 照合失敗の間の推測航法の最長 (go_stop は 0)
        self.reset()

    def reset(self):
        self.p = np.zeros(2); self.v = np.zeros(2)       # 出発時の座標での位置と速度
        self.tree = None; self.ref = None; self.key_p = np.zeros(2)
        self.t_ok = None; self.n = 0; self.n_bad = 0; self.why = ''; self.frac = 0.0; self.rms = 0.0
        self.hist = []; self.n_fixed = 0; self.yaw = 0.0; self.key_yaw = 0.0; self.yaw_ok = 0.0; self.t_last_good = 0.0; self.n_coast = 0; self.ph = []; self.p_good = np.zeros(2); self.v_good = np.zeros(2)

    def pose(self):
        return float(self.p[0]), float(self.p[1])

    def update_scan(self, ranges, angle_min, angle_inc, t, yaw, rmin=0.25, rmax=30.0, step=2, wz=0.0, v=0.0, time_inc=0.0):
        """yaw: 出発からのジャイロの積分 (rad、+ 左)。返り値 (x, y, ok)
        wz (rad/s)・v (m/s)・time_inc (光線ごとの時間 s) を渡すと、スキャンの途中で車が回った・進んだ分を最後の光線の時刻にそろえる
        (11/5 旋回 41 度/s: 1 回のスキャンで ~0.5 度、10 m 先で 0.1 m ゆがみ照合が通らなかった)"""
        r = np.asarray(ranges, float); ang = angle_min + np.arange(r.size) * angle_inc
        ok = np.isfinite(r) & (r > rmin) & (r < rmax)
        x, y = self.pose()
        while len(self.hist) > 1 and t - self.hist[1][0] >= self.FIXED_LAG: self.hist.pop(0)
        self.n_fixed = 0
        if self.hist and t - self.hist[0][0] >= self.FIXED_LAG * 0.75:
            t0, r0, x0, y0 = self.hist[0]
            if math.hypot(x - x0, y - y0) > self.FIXED_MIN_MOVE and r0.size == r.size:
                with np.errstate(invalid='ignore'):
                    fixed = ok & np.isfinite(r0) & (np.abs(r - r0) < self.FIXED_TOL)
                self.n_fixed = int(fixed.sum()); ok &= ~fixed
        self.hist.append((t, r, x, y)); self.yaw = yaw
        idx = np.flatnonzero(ok)[::step]
        c, s = math.cos(yaw), math.sin(yaw)
        px, py = r[idx] * np.cos(ang[idx]), r[idx] * np.sin(ang[idx])
        if time_inc > 0 and (abs(wz) > 1e-3 or abs(v) > 1e-3):
            dt_i = -(r.size - 1 - idx) * time_inc                    # 最後の光線から見て何秒前か (負)
            a_i = wz * dt_i; ca, sa = np.cos(a_i), np.sin(a_i)        # その時の車の向き (今から見て)
            px, py = ca * px - sa * py + v * dt_i, sa * px + ca * py   # 今の車の座標へ (前進分は x に)
        Pw = np.column_stack([c * px - s * py, s * px + c * py])    # 出発時の向きに回した点 (位置は足していない)
        return self._update(Pw, t)

    def _update(self, Pw, t):
        self.n += 1
        if self.tree is None:
            if len(Pw) < 100: self.why = 'few'; return 0.0, 0.0, False
            self.ref = Pw + self.p; self.tree = cKDTree(self.ref); self.t_ok = t; self.key_yaw = self.yaw; self.yaw_ok = self.yaw; self.t_last_good = t
            return (*self.pose(), True)
        dt = max(0.0, t - self.t_ok)
        # 初期値: 速さ × ジャイロの向き (旋回中は速度ベクトルのままだと外れる)。前の照合の時の向きとの平均で進める
        spd = float(np.hypot(*self.v)); hm = 0.5 * (self.yaw + self.yaw_ok)
        guess = self.p + spd * min(dt, 0.5) * np.array([math.cos(hm), math.sin(hm)])
        tn, frac, rms = icp_translation(self.tree, self.ref, Pw, guess)
        self.frac, self.rms = frac, rms
        d = tn - self.p
        self.why = 'match' if (frac < self.MIN_FRAC or rms > self.MAX_RMS) else ''
        dg = tn - self.p_good; tg = max(t - self.t_last_good, 0.025); vg = float(np.hypot(*self.v_good))
        if self.why: pass
        elif np.hypot(*dg) > min(self.GATE_V, vg + self.A_MAX * tg) * tg + 0.04: self.why = 'jump'   # 最後に合った位置・速度から、ありえない加速 (11/5 20:08: 0.2 s で 0.55→1.17 m/s を受け入れた)   # 最後に照合が合った位置から (推測で進めた位置からだと、推測が遅いと正しい位置を捨てた)
        elif dg[0] * math.cos(hm) + dg[1] * math.sin(hm) < -0.05: self.why = 'back'   # 最後に合った位置から (推測で進めた位置からだと推測が速すぎると正しい位置を捨てた)     # 今の向きで前へしか進まない (出発時の向き基準だと 180 度ターン後に全部捨てた)
        else: self.why = ''
        if self.why:
            self.n_bad += 1; self.n_coast += 1
            if self.coast_s > 0 and t - self.t_last_good <= self.coast_s:
                self.p = guess; self.t_ok = t; self.yaw_ok = self.yaw   # 失敗の間は速さ×ジャイロの向きで進める (coast_s まで)
            return (*self.pose(), False)
        # 速度は 0.2 s 前の位置との差で (1 スキャンの差だと位置の揺れ 5 mm で ±0.3 m/s の雑音、11/5 静止で確認)
        self.ph.append((t, tn.copy()))
        while len(self.ph) > 2 and t - self.ph[1][0] >= self.V_WIN: self.ph.pop(0)
        if t - self.ph[0][0] > 0.12: self.v = (tn - self.ph[0][1]) / (t - self.ph[0][0])
        self.t_last_good = t; self.p_good = tn.copy(); self.v_good = self.v.copy()
        self.p = tn; self.t_ok = t; self.yaw_ok = self.yaw
        if np.hypot(*(self.p - self.key_p)) > self.KEY_EVERY or abs(self.yaw - self.key_yaw) > self.KEY_YAW:
            self.ref = Pw + self.p; self.tree = cKDTree(self.ref); self.key_p = self.p.copy(); self.key_yaw = self.yaw
        return (*self.pose(), True)
