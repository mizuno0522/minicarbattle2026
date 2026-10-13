#!/usr/bin/env python3
"""M-05 後輪エンコーダのフレームを、左右の走行距離と速度に直す (ROS に依存しない部品)。

arduino_bridge が 0x20〜0x25 のチャンネルを受けたら feed() に渡す。1 束 (20 ms) がそろうと
RearSample を返すので、/sensors/wheel_distance (増分) と /sensors/rear_wheels を出す。

FW (rear_odom.h) が 20 ms ごとに送る順番:
  CH_ODO_T  (0x20)  Nano の時刻 micros() >> 6 の下位 16 bit (64 µs 単位、4.19 s で一巡)
  CH_ODO_L  (0x21)  左のカウント (int32 の下位 16 bit)
  CH_ODO_LA (0x22)  左の最後のカウントからの経過 (64 µs 単位、0xFFFF = 4.19 s 以上)
  CH_ODO_R  (0x23)  右のカウント
  CH_ODO_RA (0x24)  右の経過
  CH_ODO_ERR(0x25)  200 ms ごと。上位 8 bit = 左の不正遷移の累計、下位 8 bit = 右 (どちらも 256 で一巡)

速度は「数えた数 ÷ 区間」ではなく、カウントが変わった時刻どうしの間隔で割る (M/T 法)。
Nano の時刻で測るので USB の遅れの揺らぎが入らず、低速でも 0.62 m/s 刻みのような粗さが出ない。
"""
from dataclasses import dataclass, field

CH_ODO_T, CH_ODO_L, CH_ODO_LA, CH_ODO_R, CH_ODO_RA, CH_ODO_ERR = 0x20, 0x21, 0x22, 0x23, 0x24, 0x25
ODO_CHANNELS = (CH_ODO_T, CH_ODO_L, CH_ODO_LA, CH_ODO_R, CH_ODO_RA, CH_ODO_ERR)
TICK_S = 64e-6
AGE_SAT = 0xFFFF


def _wrap16(d):
    """16 bit の差を -32768〜32767 に直す。"""
    return ((d + 0x8000) & 0xFFFF) - 0x8000


@dataclass
class _Wheel:
    mpc: float                      # m/カウント (符号で前後をそろえる)
    count: int | None = None        # 展開した累積カウント
    raw: int = 0                    # 直前に受けた 16 bit の値
    ref_count: int = 0              # 速度を測る区間の始まり
    ref_t: float | None = None      # その時刻 (Nano の秒)
    last_edge_t: float | None = None
    v: float = 0.0
    err_raw: int | None = None
    err_rate: float = 0.0           # 不正遷移/s (指数平均)
    still_t: float = 0.0            # カウントが変わらない時間


@dataclass
class RearSample:
    t: float                        # Nano の時刻 [s] (展開済み)
    d_left: float                   # この束の走行距離 [m]
    d_right: float
    v_left: float                   # [m/s]
    v_right: float
    d: float                        # 後車軸中心 (使える輪の平均)
    v: float
    yaw_rate: float                 # (v_right - v_left) / tread [rad/s]、片側が使えないときは nan
    valid_left: bool = True
    valid_right: bool = True
    notes: list = field(default_factory=list)


class RearOdomDecoder:
    def __init__(self, m_per_count_left, m_per_count_right, tread_m,
                 min_counts=4, min_window_s=0.10, stop_s=0.25,
                 err_rate_max=20.0, stuck_s=0.3, stuck_other_v=0.5):
        self.w = [_Wheel(m_per_count_left), _Wheel(m_per_count_right)]
        self.tread = tread_m
        self.min_counts = min_counts        # 速度を出すのに要るカウント数 (1 電気角周期 = 4)
        self.min_window_s = min_window_s    # ただしこの時間たてば少なくても出す
        self.stop_s = stop_s                # これより長くカウントが無ければ 0 m/s
        self.err_rate_max = err_rate_max    # 不正遷移がこれを超えたら使わない
        self.stuck_s = stuck_s              # 反対の輪が走っているのにこの時間止まっていたら使わない
        self.stuck_other_v = stuck_other_v
        self._t_raw = None
        self._t = 0.0
        self._pending = {}

    # ------------------------------------------------------------------
    def feed(self, ch, value):
        """1 フレーム渡す。束がそろったら RearSample、まだなら None。"""
        if ch == CH_ODO_ERR:
            self._errors(value)
            return None
        if ch == CH_ODO_T:
            self._pending = {CH_ODO_T: value}
            return None
        if CH_ODO_T not in self._pending:
            return None                     # 束の途中から受け始めた
        self._pending[ch] = value
        if ch != CH_ODO_RA:
            return None
        p, self._pending = self._pending, {}
        if any(c not in p for c in (CH_ODO_L, CH_ODO_LA, CH_ODO_R)):
            return None
        return self._batch(p)

    def reset(self):
        """Nano の再起動 (版の通知) やリンク断のあと。距離の基準を取り直す。"""
        for w in self.w:
            w.count = None
            w.ref_t = None
            w.v = 0.0
        self._t_raw = None

    # ------------------------------------------------------------------
    def _time(self, raw):
        if self._t_raw is None:
            self._t_raw, self._t = raw, 0.0
            return self._t, 0.0
        dt = ((raw - self._t_raw) & 0xFFFF) * TICK_S
        self._t_raw = raw
        if dt > 1.0:                        # 1 秒以上来なかった: 一巡を見失った可能性 → 取り直し
            self.reset()
            self._t_raw = raw
            return self._t, None
        self._t += dt
        return self._t, dt

    def _batch(self, p):
        t, dt = self._time(p[CH_ODO_T])
        out_d, out_v, ok = [0.0, 0.0], [0.0, 0.0], [True, True]
        for i, (cc, ca) in enumerate(((CH_ODO_L, CH_ODO_LA), (CH_ODO_R, CH_ODO_RA))):
            w = self.w[i]
            raw = p[cc]
            if w.count is None or dt is None:      # 最初の束・取り直し: 基準だけ取る
                w.raw = w.count = w.ref_count = raw
                w.ref_t = w.last_edge_t = None
                continue
            dc = _wrap16(raw - w.raw)
            w.raw = raw
            w.count += dc
            out_d[i] = dc * w.mpc
            age = p[ca]
            edge_t = None if age >= AGE_SAT else t - age * TICK_S
            if dc != 0 and edge_t is not None:
                w.still_t = 0.0
                if w.ref_t is None:
                    w.ref_count, w.ref_t = w.count, edge_t
                else:
                    n = w.count - w.ref_count
                    span = edge_t - w.ref_t
                    if span > 1e-4 and (abs(n) >= self.min_counts or span >= self.min_window_s):
                        w.v = n * w.mpc / span
                        w.ref_count, w.ref_t = w.count, edge_t
                w.last_edge_t = edge_t
            else:
                w.still_t += dt
                since = (t - w.last_edge_t) if w.last_edge_t is not None else float('inf')
                if since >= self.stop_s:
                    w.v = 0.0
                    w.ref_t = None
                elif since > 0:
                    # 次のカウントはまだ来ていない → 速さは高々 1 カウント / 経過時間
                    bound = abs(w.mpc) / since
                    if abs(w.v) > bound:
                        w.v = bound if w.v > 0 else -bound
            out_v[i] = w.v
            ok[i] = w.err_rate <= self.err_rate_max
        # 片側だけ止まっている (センサ外れ・ギャップ不良・輪が浮いた) を弾く
        for i in (0, 1):
            other = self.w[1 - i]
            if self.w[i].still_t >= self.stuck_s and abs(other.v) >= self.stuck_other_v:
                ok[i] = False
        notes = []
        if ok[0] and ok[1]:
            d, v = (out_d[0] + out_d[1]) / 2, (out_v[0] + out_v[1]) / 2
            yaw = (out_v[1] - out_v[0]) / self.tread
        elif ok[0] or ok[1]:
            i = 0 if ok[0] else 1
            d, v, yaw = out_d[i], out_v[i], float('nan')
            notes.append(f'{"右" if i == 0 else "左"}輪を使わない')
        else:
            d, v, yaw = 0.0, 0.0, float('nan')
            notes.append('両輪とも使えない')
        return RearSample(t, out_d[0], out_d[1], out_v[0], out_v[1], d, v, yaw, ok[0], ok[1], notes)

    def _errors(self, value):
        for i, raw in enumerate(((value >> 8) & 0xFF, value & 0xFF)):
            w = self.w[i]
            if w.err_raw is not None:
                n = (raw - w.err_raw) & 0xFF
                w.err_rate = 0.8 * w.err_rate + 0.2 * (n / 0.2)
            w.err_raw = raw
