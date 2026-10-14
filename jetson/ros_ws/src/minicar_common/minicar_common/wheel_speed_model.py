"""車輪速センサが無いときの、スロットルと舵の指令からの車輪速の見積もり。
実機のブリッジ (arduino_bridge.py) と sim (vehicle_sim.py) が同じ実装を使う。

kind:
  lag  2026-10-10〜10-12 の式。目標速度 gain × (thr − offset) への一次遅れ (tau_s)、減速は惰行・ブレーキの率で頭打ち
  esc  2026-10-12 の録画から取り出した車の式 (tools/realcar_run/ident_truth.py)。lag は実車より約 15% 速く出ていた
       (立ち上がりが速すぎ・加速の上限なし・大きく切ったときの抵抗なし)。
       加速 = min(accel_max, (gain × (thr − offset) − v) / tau)、惰行 = coast_c0 + coast_c1 × v、
       ブレーキ = 惰行 + brake_gain × |thr|、舵を大きく切ると steer_drag_gain × max(0, |曲率| − kappa0) を引く
後退はどちらも同じ (低速だけ、lag の式)。reverse_wait_s は FW が後退へ切り替えるまで見積もりを後ろへ進めない時間。
時刻は step() の dt の積算で持つ (sim の時刻は /odom/reset で巻き戻る)。"""
from bisect import bisect_right
from collections import deque

# 指令 (steer_norm) → 曲率 [1/m]。2026-10-12 の M-05 (ident_truth_2026-10-12.json)
STEER_CURVE_CMD = (-0.75, -0.65, -0.55, -0.45, -0.35, -0.25, -0.15, -0.05, 0.05, 0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75)
STEER_CURVE_KAPPA = (-1.18, -1.11, -1.05, -0.97, -0.77, -0.58, -0.37, -0.18, -0.02, 0.13, 0.34, 0.55, 0.76, 0.88, 0.99, 1.27)

ESC_DEFAULTS = dict(gain=10.5, v_max=3.6, tau_s=0.83, accel_max=2.8, coast_c0=0.6, coast_c1=0.2, brake_gain=1.5,
                    steer_drag_gain=1.0, steer_drag_kappa0=0.7, steer_delay_s=0.14)


def _interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = bisect_right(xs, x)
    return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])


class ThrottleSpeedModel:
    def __init__(self, kind='lag', gain=10.0, offset=0.075, v_max=1.2, tau_s=0.3, coast_decel=0.6, brake_decel=None,
                 brake_gain=0.0, brake_max=4.5, reverse_wait_s=0.0, esc=None,
                 steer_curve_cmd=STEER_CURVE_CMD, steer_curve_kappa=STEER_CURVE_KAPPA):
        self.kind = kind
        self.gain, self.offset, self.v_max = gain, offset, v_max
        self.tau_s = max(1e-3, tau_s)
        self.coast_decel, self.brake_decel = coast_decel, brake_decel     # coast_decel < 0: 減速の頭打ちなし
        self.brake_gain, self.brake_max = brake_gain, brake_max
        self.reverse_wait_s = reverse_wait_s
        self.esc = dict(ESC_DEFAULTS)
        self.esc.update(esc or {})
        self.curve_cmd, self.curve_kappa = tuple(steer_curve_cmd), tuple(steer_curve_kappa)
        self.reset()

    def reset(self):
        self.v = 0.0
        self._neg_t = 0.0
        self._last_fwd = False
        self._t = 0.0
        self._steer_q = deque()
        self._steer = 0.0

    def _reverse_target(self, thr, dt):
        """後退の目標速度 (0 以下)。前進のあとは FW の切り替えが済むまで 0。"""
        v_t = -max(0.0, min(0.6, 1.5 * (-thr - 0.08)))
        if self.reverse_wait_s > 0.0:
            if thr > 0.0625:
                self._last_fwd, self._neg_t = True, 0.0
            elif thr < -0.0625:
                self._neg_t += dt
                if self._neg_t >= self.reverse_wait_s:
                    self._last_fwd = False
            else:
                self._neg_t = 0.0
            if self._last_fwd:
                v_t = 0.0
        return v_t

    def step(self, thr, steer, dt):
        """thr: 実際に出しているスロットル (上限で切ったあと、-1〜1)、steer: 出している舵 (steer_norm)。戻り値は速度 [m/s]。"""
        if self.kind == 'esc':
            return self._step_esc(thr, steer, dt)
        v_rev = self._reverse_target(thr, dt)
        v_t = max(0.0, min(self.v_max, self.gain * (thr - self.offset))) if thr > 0.0 else v_rev
        v_new = self.v + min(1.0, dt / self.tau_s) * (v_t - self.v)
        if self.coast_decel >= 0.0 and self.v > 0.0 and v_new < self.v:
            # 前進中の減速は、惰行かブレーキかで決まる率より速くは落とさない
            if thr >= 0.0:
                a_dec = self.coast_decel
            elif self.brake_gain > 0.0 or self.brake_decel is None:
                a_dec = min(self.brake_max, self.coast_decel + self.brake_gain * (-thr))
            else:
                a_dec = self.brake_decel
            v_new = max(v_new, self.v - a_dec * dt)
        self.v = v_new
        return self.v

    def _step_esc(self, thr, steer, dt):
        e = self.esc
        self._t += dt
        self._steer_q.append((self._t, steer))
        while self._steer_q and self._steer_q[0][0] <= self._t - e['steer_delay_s']:
            self._steer = self._steer_q.popleft()[1]
        v_rev = self._reverse_target(thr, dt)
        v = self.v
        kappa = abs(_interp(self._steer, self.curve_cmd, self.curve_kappa))
        drag = e['steer_drag_gain'] * max(0.0, kappa - e['steer_drag_kappa0'])
        coast = e['coast_c0'] + e['coast_c1'] * abs(v)
        if thr > 0.0:
            v_ss = max(0.0, min(e['v_max'], e['gain'] * (thr - self.offset)))
            a = min(e['accel_max'], (v_ss - v) / e['tau_s'])
            if v < 0.03 and a <= drag:
                a = -v / 0.3                              # 動き出せない (舵を大きく切ったまま弱いスロットル)
            else:
                a = (max(a, -coast) if v > 0.0 else a) - (drag if v > 0.0 or a > drag else 0.0)
            self.v = v + a * dt if v < 0.0 else max(0.0, v + a * dt)
        elif v > 0.05:
            self.v = max(0.0, v - (coast + drag + e['brake_gain'] * (-thr)) * dt)
        else:
            self.v = v + min(1.0, dt / 0.3) * (v_rev - v)   # 止まる・後退 (lag と同じ)
        return self.v
