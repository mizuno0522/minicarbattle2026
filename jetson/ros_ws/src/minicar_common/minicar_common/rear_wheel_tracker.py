"""後輪 (駆動しない車輪) の帯を数えるセンサから、車体の中心の走行距離と速さを出す。
実機のブリッジ (arduino_bridge.py) と sim (vehicle_sim.py) が同じ実装を使う。

後輪は転がるだけなので「回っていれば動いている、回っていなければ止まっている」とし、いつでも数える (LiDAR には頼らない)。
センサはタイヤの白い帯 (1 周 6 本) を 1 本ずつ数えるだけで、1 本は約 30 mm と粗く、向きも分からない。
距離は本数 × 1 本の距離をそのまま出す (スロットルからの見積もりは使わない)。

RearWheelTracker
  速さ: 直近 0.3 秒の本数 × 1 本の距離 ÷ 時間。0.1 m/s 刻みで、約 0.15 秒遅れる。1 本も来ない間は
        「1 本の距離 ÷ 最後の 1 本からの時間」より速くしない (止まったら早く 0 へ下げる)
  向き: Nano の後退の手順 (1.2 秒以上、止まるまでブレーキ → 中立 → 後退) をなぞる。ブレーキ中の負のスロットルを後退と数えない
  片輪: 車体の中心の速さ = 車輪の速さ + ヨーレート × 車輪の横位置 (左が正。右の後輪なら負)

WheelStopGuard
  スロットルを開けているのに 1 本も来なければ、アクセルを切ってブレーキにする (壁か、センサの故障かは見分けない)。
  速さは 0 になるので、いつもの脱出が始まる。脱出の後退でも 1 本も来なければ故障とみて走行をやめる
"""

from collections import deque

THR_DRIVE = 0.0625       # Nano の不感帯 (25 us / 400 us)。これを超えるスロットルを「動かす指令」とみなす
REV_BRAKE_MIN_S = 1.2    # ここから 4 つは minicar_fw_2026.ino の REVERSE_* と同じ値
REV_BRAKE_MAX_S = 2.0
REV_STOPPED_S = 0.15
REV_NEUTRAL_S = 0.10


class RearWheelTracker:
    def __init__(self, metres_per_pulse, lateral_offset_m=0.0, v_max=7.0, window_s=0.3):
        self.d = float(metres_per_pulse)
        self.y_w = float(lateral_offset_m)
        self.v_max = v_max
        self.window_s = window_s
        self.reset()

    def reset(self):
        self.v = 0.0            # 車体の中心の速さ [m/s] (後退は負)
        self.direction = 1
        self.reversing = False  # Nano が後退の駆動を出している (はず)
        self.t_since_pulse = 1e3
        self.wheel_v = 0.0      # 車輪の速さの大きさ
        self.dropped = 0        # あり得ない速さとして捨てた本数の合計
        self._hist = deque()    # 直近 window_s の (時間, 本数)
        self._seen = False
        self._last_fwd = True
        self._rev_phase, self._rev_t = None, 0.0
        self._t_fwd = 0.0

    @property
    def in_reverse(self):
        """Nano が後退の状態 (次の負のスロットルはブレーキでなく後退の駆動になる)"""
        return not self._last_fwd

    def _update_direction(self, thr, dt):
        self.reversing = False
        if thr > THR_DRIVE:
            self._rev_phase = None
            self._last_fwd = True
            if self.direction < 0:                 # 後退 → 前進: いったん止まるので、本数が途切れるか 0.5 秒で前進とみなす
                self._t_fwd += dt
                if self.t_since_pulse >= REV_STOPPED_S or self._t_fwd >= 0.5:
                    self._flip(1)
            return
        self._t_fwd = 0.0
        if thr >= -THR_DRIVE:
            self._rev_phase = None
            return
        if not self._last_fwd:
            self.reversing = True
            self._flip(-1)
            return
        if self._rev_phase is None:
            self._rev_phase, self._rev_t = 'brake', 0.0
        self._rev_t += dt
        if self._rev_phase == 'brake':
            stopped = not self._seen or self.t_since_pulse >= REV_STOPPED_S
            if (self._rev_t >= REV_BRAKE_MIN_S and stopped) or self._rev_t >= REV_BRAKE_MAX_S:
                self._rev_phase, self._rev_t = 'neutral', 0.0
        elif self._rev_t >= REV_NEUTRAL_S:
            self._rev_phase = None
            self._last_fwd = False
            self._flip(-1)

    def _flip(self, direction):
        if self.direction != direction:
            self.direction = direction
            self.wheel_v = 0.0
            self._hist.clear()

    def step(self, pulses, thr, yaw_rate, dt):
        """1 メッセージ (約 50 ms) 進め、車体の中心が進んだ距離 [m] を返す (後退は負)。

        pulses: この間に数えた本数、thr: 出しているスロットル (負はブレーキ・後退)、
        yaw_rate: 左回りが正 [rad/s] (無ければ 0)
        """
        dt = max(0.0, min(0.2, dt))
        # あり得ない速さの本数 (雑音) は捨てる。+2 は帯の間隔のむらと受信の揺れのぶん
        most = int(min(self.v_max, self.wheel_v + 2.0) * max(dt, 0.05) / self.d) + 2
        n = min(max(0, int(pulses)), most)
        self.dropped += max(0, int(pulses) - n)
        self._seen = self._seen or n > 0
        self.t_since_pulse = 0.0 if n else self.t_since_pulse + dt
        self._update_direction(thr, dt)

        h = self._hist
        h.append((dt, n))
        span = sum(x[0] for x in h)
        while len(h) > 1 and span - h[0][0] >= self.window_s - 1e-3:
            span -= h.popleft()[0]
        # 発進や向きを変えた直後は窓が埋まっていないので、足りないぶんは止まっていたとみなす
        u = sum(x[1] for x in h) * self.d / max(self.window_s, span)
        if not n:
            u = min(u, self.d / max(1e-3, self.t_since_pulse))
        self.wheel_v = min(self.v_max, u)
        turn = yaw_rate * self.y_w if self.wheel_v > 0.05 else 0.0
        self.v = self.direction * self.wheel_v + turn
        return self.direction * n * self.d + turn * dt


class WheelStopGuard:
    OK, CUT, FAULT = 'ok', 'cut', 'fault'

    def __init__(self, stop_s=1.0, stop_fast_s=0.3, fast_v=1.0, brake_s=1.0, brake_thr=-0.5):
        # 走っている (fast_v 以上) 途中で急に来なくなるのは、転がる車輪ではありえない減り方 (1 m/s で 1 本 30 ms) なので早く切る
        self.stop_s, self.stop_fast_s, self.fast_v = stop_s, stop_fast_s, fast_v
        # ブレーキのまま終える: Nano は負のスロットルが REV_BRAKE_MIN_S 続くと後退へ移るので、それより短くする
        assert brake_s <= REV_BRAKE_MIN_S - 0.15
        self.brake_s, self.brake_thr = brake_s, brake_thr
        self.reset()

    def reset(self):
        self.state = self.OK
        self._t_open = 0.0       # 動かす指令を出していて 1 本も来ない時間
        self._t_cut = 0.0
        self._v_last = 0.0       # 最後の 1 本のときの速さ
        self._tried = False      # アクセルを切ったあと、まだ 1 本も来ていない

    def step(self, pulses, thr_cmd, tracker, dt):
        """指令 thr_cmd を見て、実際に出すスロットルを返す"""
        if self.state == self.FAULT:
            return 0.0
        if pulses:
            self._t_open, self._tried, self._v_last = 0.0, False, tracker.wheel_v
        if self.state == self.CUT:
            self._t_cut += dt
            if self._t_cut < self.brake_s:
                return self._brake(tracker)
            if thr_cmd > THR_DRIVE:                  # 脱出が後退を出すまで、前へは出さない
                return 0.0
            self.state = self.OK
            self._t_open = self._v_last = 0.0
        driving = thr_cmd > THR_DRIVE or tracker.reversing
        self._t_open = self._t_open + dt if driving and not pulses else 0.0
        limit = self.stop_fast_s if self._v_last >= self.fast_v and thr_cmd > THR_DRIVE else self.stop_s
        if self._t_open < limit:
            return thr_cmd
        self._t_open = self._t_cut = 0.0
        if self._tried:
            self.state = self.FAULT
            return 0.0
        self._tried = True
        self.state = self.CUT
        return self._brake(tracker)

    def _brake(self, tracker):
        # 後退の駆動に入っている間は、負のスロットルがそのまま後ろへの駆動になるので中立にする
        return 0.0 if tracker.in_reverse else self.brake_thr
