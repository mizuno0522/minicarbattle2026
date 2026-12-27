#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""787B (4 ローター) のエンジン音と走行音を、アクセル開度と車速からリアルタイムに合成する。ROS には依存しない。

元の式は jetracer_sim の tools/engine_sound.py (Unity の EngineAudio.cs と同じ式) の 'b787'。
実機向けに次を変えた (sim 側には戻していない。2026-12-22):
  - アクセル開度は指令 (throttle_norm) をそのまま使う。元は加速度からの推定で、一定速度だと開度が 0.25 に張り付いていた
  - 回転数に慣性を持たせる。発進時の半クラッチ (車速より先に回転が上がる)、停車中の空ぶかし、レブリミッター
  - シフトアップ時の点火カット (回転が落ちて一瞬途切れる)、シフトダウン時のブリッピング
  - アクセルオフ: 燃焼が間引かれて「バラバラ」した音、戻した瞬間のアフターファイア (パンパン音とパチパチ音)
  - 小型 Bluetooth スピーカー (A106Pro) 向け: 出ない低域を切り、低域の倍音で迫力を補い、リミッターで音割れを防ぐ
  - サンプルごとの Python ループをやめ、フィルタは scipy.signal.lfilter でブロックごとに処理 (Orin Nano で 1 コアの数 %)

  python3 -m minicar_common.engine_synth --out /tmp/787b_rt.wav     # 決まった走り方を鳴らして WAV に (聴いて確かめる用)
"""
import math

import numpy as np

if not hasattr(np, 'trapz'):                                          # numpy 2 で名前が変わった
    np.trapz = np.trapezoid
from scipy.ndimage import minimum_filter1d
from scipy.signal import butter, lfilter

SR = 44100
BLOCK = 512

# 787B の声。form_* 〜 wobble は tools/engine_sound.py の VOICES['b787'] と同じ値
B787 = dict(
    pulses=4, cycle=4, idle=1900.0, red=9000.0, limiter=9300.0, gears=[0.36, 0.52, 0.67, 0.83, 1.0],
    sharp=5.0, rasp=0.45, form_hz=[230, 640, 1500], form_gain=[1.3, 1.0, 0.75], form_q=1.6,
    pipe_hz=230, pipe_fb=0.42, drive=2.6, whine=0.008, wind=0.5, level=0.55,
    direct=0.6, cut_hi=5000.0, tilt=3200.0, wobble=0.02,
    # ここから実機向けに足したもの
    launch_rpm=5200.0,      # 発進で半クラッチのとき、全開で回る回転数
    rev_up=16000.0,         # 空ぶかしの吹け上がり [rpm/s] (ロータリーは軽い)
    rev_down=7000.0,        # アクセルを戻したときの回転の落ち [rpm/s]
    shift_cut_s=0.07,       # シフトアップの点火カット
    shift_min_s=0.35,       # シフトアップの間隔の下限 (実機は 2 秒足らずで最高速に届くので、これより速く 5 速まで行かせない)
    blip_s=0.14,            # シフトダウンのブリッピング
    down_min_s=0.25,
    frac_up_s=2.8,          # 音の車速が 0 → 最高速に上がる最短の時間 (787B らしい間隔でシフトさせる)
    frac_down_s=0.8,        # 下がる最短の時間 (ブレーキ・停止は実機に遅れないように速め)        # シフトダウンの間隔の下限 (急ブレーキで一気に 1 速まで落とさない)
)
# 荒い方 (2026-12-22、ユーザーが挙げた 787B の動画 2 本のうち、甲高い sample2.mp3 に合わせた)
# 走行 (燃焼 300〜740 Hz) とアイドル (約 135 Hz) の 5 つの回転域で、倍音・倍音の間の雑音・高域の比が動画に近づくように値を探した。
# 甲高さは 2〜6 倍音の強さと基本音の高さで決まる。red は動画の最高音 (約 740 Hz) に合わせた音の上だけの値で、実車のレッドゾーンは 9000
B787_RAW = dict(B787, red=11000.0, limiter=11300.0, launch_rpm=6400.0, rev_up=19500.0, rev_down=8500.0,
                sharp=2.5, rasp=0.52, drive=0.1, direct=1.12, cut_hi=3200.0, cut_lo=122.0, tilt=8600.0, wobble=0.035,
                form_hz=[664, 1412, 1907], form_gain=[0.42, 0.71, 0.98], form_q=2.2, pipe_hz=798, pipe_fb=0.155,
                hp_red=245.0, grit=2.35, idle=2050.0, idle_miss=0.5, level=1.0,
                crackle=0.0,                                        # まばらな破裂音 (パチパチ) は動画にないので鳴らさない
                pop=0.0,                                            # アフターファイアの「パン」も動画にないので鳴らさない
                # 音の車速の伸び [1/s]。動画のように 1 つのギアで数秒かけて音を上げる (実車速には厳密に合わせない)。
                # clutch: 半クラッチの間、mid: つながってから 4 速まで、top: 5 速 (全開の間、最高音まで上がり続ける)
                stretch=dict(clutch=0.36, mid=0.08, top=0.035, relax=0.15, play=0.03),
                # 以下は動画と同じ回転の上がり方で鳴らして FFT で比べ、倍音ごとの音量・音程の揺れと 1/4 次の線を合わせた値
                bias=4.35, whine=0.0,                               # ローターごとの個体差を強く。ギアの唸りは動画にない線 (5.75 次) になるので切る
                flutter=([2.56, 10.1, 23.2], 0.49, 2.1, 0.83))      # 反射の長さ [ms]、強さ、長さの揺れ幅 [ms]、揺れの速さ [Hz]
# 生っぽさを足した方 (2026-12-27)。b787_raw は倍音の強さだけ動画に合っていて、機械っぽく迫力がなかった。live = 燃焼ごとのばらつき・
# 燃焼に合わせて噴く雑音・荒さ・響き・つぶさない音量で、倍音「以外」を動画に合わせる (値の意味は _Live)
# 値は動画の 9 区間で合わせ、使わなかった 44 区間で確かめた (raw 1.55 → 1.12、音割れ対策の cap・先読みリミッター・out 0.7 の後は 1.27。動画の区間どうしの差は 0.78)。アイドルは合わせていない
B787_LIVE = dict(B787_RAW, sharp=3.192, bias=2.535, cut_hi=2128.0, tilt=7168.0, hp_red=147.9, direct=1.211,
                 live=dict(cyc=0.456, rot=0.182, jit=0.0484, burst=0.109, burst_tau=0.179, burst_lo=348.0, burst_hi=3170.0,
                           rough=0.164, gust=0.302, body=0.162, body_hz=259.0, rev=0.459, rev_s=0.374, out=0.7, wander=1.2, wander_db=1.03, cap=2.2))
VOICES = {'b787': B787, 'b787_raw': B787_RAW, 'b787_live': B787_LIVE}
BIAS = [0.00, 0.18, -0.12, 0.07]


try:                                                                 # lfilter の中身を直接呼ぶ (1 回ごとの引数の検査を省く。結果は同じ)
    from scipy.signal._sigtools import _linear_filter

    def _lfilt(b, a, x, zi):
        return _linear_filter(b, a, x, -1, zi)

    _lfilt(np.array([1.0, 0.0]), np.array([1.0, 0.0]), np.zeros(4), np.zeros(1))
except Exception:  # noqa: BLE001
    def _lfilt(b, a, x, zi):
        return lfilter(b, a, x, zi=zi)

_IDX = {}


def _ramp(a, b, n, endpoint=True):
    """np.linspace と同じ値 (短いブロックで何度も呼ぶので、検査を省いて速くしたもの)"""
    i = _IDX.get(n)
    if i is None:
        i = _IDX[n] = np.arange(n, dtype=float)
    return i * ((b - a) / (n - 1 if endpoint else n)) + a


def _bpf(hz, q, sr):
    w = 2 * math.pi * min(hz, sr * 0.45) / sr
    alpha = math.sin(w) / (2 * q)
    a0 = 1 + alpha
    return np.array([alpha / a0, 0.0, -alpha / a0]), np.array([1.0, -2 * math.cos(w) / a0, (1 - alpha) / a0])


class _Filt:
    """係数が固定の IIR。ブロックをまたいで状態を持つ"""

    def __init__(self, b, a):
        self.b, self.a = np.asarray(b, float), np.asarray(a, float)
        self.zi = np.zeros(max(len(self.a), len(self.b)) - 1)

    def __call__(self, x):
        y, self.zi = _lfilt(self.b, self.a, x, self.zi)
        return y


class _OnePole:
    """係数がブロックごとに変わる 1 次ローパス"""

    def __init__(self):
        self.y = 0.0

    def __call__(self, x, alpha):
        y, _ = _lfilt(np.array([alpha, 0.0]), np.array([1.0, alpha - 1.0]), x, np.array([(1.0 - alpha) * self.y]))
        self.y = y[-1]
        return y


class _Flutter:
    """長さがゆっくり動く反射 (路面・壁・風) を重ねる。倍音ごとにばらばらに音量が揺れ、録音した実車のような生きた音になる"""

    def __init__(self, sr, taps_ms, gain, depth_ms, rate_hz, rng):
        self.sr, self.rng = sr, rng
        self.base = np.asarray(taps_ms, float) * sr / 1000
        self.gain, self.depth, self.rate = gain, depth_ms * sr / 1000, rate_hz
        self.w = np.zeros(len(self.base))             # 反射の長さの揺れ (標準偏差 1 のランダムな動きを 2 段ならす)
        self.w2 = np.zeros(len(self.base))
        self.d = self.base.copy()
        self.hist = np.zeros(int(self.base.max() + 5 * self.depth) + 4)
        self.norm = 1 / math.sqrt(1 + len(self.base) * gain * gain)

    def __call__(self, x):
        n, m = len(x), len(self.hist)
        a = math.exp(-2 * math.pi * self.rate * n / self.sr)
        self.w = a * self.w + math.sqrt(1 - a * a) * self.rng.standard_normal(len(self.w))
        self.w2 = a * self.w2 + (1 - a) * self.w
        d1 = np.clip(self.base + self.depth * self.w2 * math.sqrt((1 + a) / (1 - a) * (1 - a * a) / (1 + a * a)), 1.0, m - 2.0)
        buf = np.concatenate([self.hist, x])
        t = np.arange(n) + m
        y = x.copy()
        for k in range(len(d1)):
            pos = t - _ramp(self.d[k], d1[k], n, endpoint=False)
            i = pos.astype(int)
            fr = pos - i
            y += self.gain * (1 - 2 * (k % 2)) * (buf[i] * (1 - fr) + buf[np.minimum(i + 1, n + m - 1)] * fr)
        self.d = d1
        self.hist = buf[n:]
        return y * self.norm


class _Live:
    """倍音以外の「生っぽさ」。

    cyc: 燃焼ごとの強さのばらつき (対数の標準偏差)、rot: ローターごとの個体差のゆっくりした変化、jit: 燃焼の時刻の揺れ (燃焼間隔に対する比)
    burst: 燃焼に合わせて噴く雑音の強さ (burst_tau: 1 発の長さ/燃焼間隔、burst_lo〜hi: 帯域 [Hz])、rough: 15〜120 Hz の荒い音量の揺れ
    cap: 1 発の強さの上限 (平均の何倍まで。飛び抜けた一発が音割れに聞こえたので 2026-12-27 に追加)
    wander: 荒れ具合 (cyc・burst・rough) が数秒かけて澄んだ音〜荒れた音の間を動く幅 (対数の標準偏差)、wander_db: それに伴う音量の動き [dB]
    gust: 1〜6 Hz のゆっくりした音量の揺れ、body: 燃焼の低い胴鳴り (body_hz)、rev: 響き (rev_s 秒で消える)、out: 仕上げの音量 (小さいほど頭がつぶれない)
    """

    def __init__(self, p, sr, rng):
        self.p, self.sr, self.rng = p, sr, rng
        self.jit_f = self._unit(butter(2, [15, 180], 'bandpass', fs=sr))
        self.rough_f = self._unit(butter(2, [15, 120], 'bandpass', fs=sr))
        self.gust_f = self._unit(butter(1, [0.8, 6], 'bandpass', fs=sr))
        self.burst_f = self._unit(butter(1, [p['burst_lo'], p['burst_hi']], 'bandpass', fs=sr))
        self.body_f = _Filt(*_bpf(p['body_hz'], 1.0, sr))
        self.rot = np.zeros(4)
        self.lim_x = np.zeros(880)
        self.w1 = self.w2 = 0.0
        self.dirt, self.lvl, self.lvl_last = 1.0, 1.0, 1.0
        self.ph_last = None
        self.env_last = 0.0
        m = max(64, int(p['rev_s'] * sr))
        t = np.arange(m) / m
        ir = np.random.default_rng(3).standard_normal(m) * np.exp(-5.0 * t) * np.minimum(1.0, t * m / (0.004 * sr))
        ir = lfilter([0.35], [1.0, -0.65], ir)                       # 響きは高域ほど早く消える
        ir *= p['rev'] / math.sqrt(float(np.sum(ir * ir)))
        self.ir, self.n = ir, 0                                      # 響きはブロックの長さごとに区切って畳み込む (初回に用意)

    def _unit(self, ba):
        """白色雑音を通すと標準偏差が 1 になるフィルタ"""
        w = np.concatenate([np.geomspace(0.05, 100, 4000), np.linspace(100, self.sr / 2, 20000)[1:]])
        z = np.exp(-2j * np.pi * w / self.sr)
        h = np.abs(np.polyval(ba[0][::-1], z) / np.polyval(ba[1][::-1], z)) ** 2
        g = math.sqrt(float(np.trapz(h, w)) / (self.sr / 2))
        return _Filt(np.asarray(ba[0]) / g, ba[1])

    def noise(self, f, n):
        return f(self.rng.standard_normal(n))

    def step(self, dt):
        """荒れ具合と音量をゆっくり動かす (2 段のならし。標準偏差 1、時定数 0.7 秒)"""
        a = math.exp(-dt / 0.7)
        self.w1 = a * self.w1 + math.sqrt(1 - a * a) * self.rng.standard_normal()
        self.w2 = a * self.w2 + (1 - a) * self.w1 * 1.41
        w = max(-2.0, min(2.0, self.w2 * 1.0))
        self.dirt = math.exp(self.p['wander'] * w)
        self.lvl_last, self.lvl = self.lvl, 10 ** (self.p['wander_db'] * w / 20)

    def pulse_amp(self, k):
        r = self.rot
        r += -0.04 * r + 0.28 * self.rng.standard_normal(4)          # 標準偏差 1 で、数十回の燃焼かけて動く
        z = min(0.8, self.p['cyc'] * self.dirt) * self.rng.standard_normal() + math.log(max(0.1, 1 + self.p['rot'] * r[k]))
        c = math.log(self.p['cap'])
        return math.exp(c * math.tanh(z / c) if z > 0 else z)

    def limit(self, y, top=0.95, w=441):
        """先読みリミッター (10 ms 遅れる)。山の手前からなめらかに下げるので、波形の頭をつぶさない"""
        x = np.concatenate([self.lim_x, y])                          # 過去 2(w-1) サンプル + 今回
        req = np.minimum(1.0, top / np.maximum(np.abs(x), 1e-9))
        m = minimum_filter1d(req, w, origin=(w - 1) // 2)[w - 1:]     # 直近 w サンプルの最小
        c = np.cumsum(np.concatenate([[0.0], m]))
        g = (c[w:] - c[:-w]) / w
        self.lim_x = x[len(y):]
        self.lim_min = float(g.min())
        return x[w - 1:w - 1 + len(y)] * g

    def reverb(self, x):
        n = len(x)
        if n != self.n:
            parts = math.ceil(len(self.ir) / n)
            h = np.pad(self.ir, (0, parts * n - len(self.ir))).reshape(parts, n)
            self.n, self.H = n, np.fft.rfft(h, 2 * n, axis=1)
            self.X, self.pos, self.x_last = np.zeros_like(self.H), 0, np.zeros(n)
        self.pos = (self.pos - 1) % len(self.H)
        self.X[self.pos] = np.fft.rfft(np.concatenate([self.x_last, x]))
        self.x_last = x.copy()
        k = len(self.H) - self.pos
        acc = np.einsum('ij,ij->j', self.X[self.pos:], self.H[:k])
        if self.pos:
            acc = acc + np.einsum('ij,ij->j', self.X[:self.pos], self.H[k:])
        return x + np.fft.irfft(acc)[n:]


class EngineSynth:
    """update() で運転の状態を入れ、render() で次のブロックの音を返す (どちらも同じスレッドから呼ぶ)。

    pedal: アクセル開度 0〜1 (指令の throttle_norm を全開の値で割ったもの)、brake: ブレーキ中か、
    speed_frac: 車速 / 最高速 (0〜1。787B の 330 km/h に当たる実機の車速で割ったもの)、running: エンジンを回すか
    """

    def __init__(self, sr=SR, voice=None, seed=7, volume=1.0, speaker='small'):
        if isinstance(voice, str):
            voice = VOICES[voice]
        self.v = dict(B787 if voice is None else voice)
        self.sr = sr
        self.volume = volume
        self.speaker = speaker
        self.rng = np.random.default_rng(seed)
        v = self.v
        # 入力
        self.pedal_in, self.brake_in, self.frac_in, self.running = 0.0, False, 0.0, True
        self.frac = 0.0                # 音に使う車速 (実機の車速に、加速の速さの上限をつけて追従)
        self.frac_ref = 0.0            # 細かい揺れを除いた実車速 (stretch のとき)
        # エンジンの状態
        self.pedal = 0.0
        self.rpm = v['idle']
        self.gear = 1
        self.cut_t = self.blip_t = 0.0
        self.since_shift = 9.0
        self.lift_hist = []          # 直近 0.15 秒のアクセル (戻した瞬間を見つける)
        self.overrun = 0.0
        self.pop_env = 0.0
        self.thr_eff = 0.0
        self.on = 1.0                # エンジンの音量 (止めるときに下げる)
        # 合成の状態
        self.phase, self.event, self.amp, self.wob = 0.0, 0, 1.0, 0.0
        self.prev_f0 = self.rpm / 60 * v['pulses']
        self.prev_eng_amp = self.prev_road = self.prev_wind = 0.0
        c = math.exp(-2 * math.pi * 30 / sr)
        self.hp = _Filt([c, -c], [1.0, -c])
        self.bp = [_Filt(*_bpf(v['form_hz'][k], v['form_q'], sr)) for k in range(3)]
        plen = max(8, round(sr / v['pipe_hz']))
        a = np.zeros(plen + 1)
        a[0], a[plen] = 1.0, -v['pipe_fb']
        self.pipe = _Filt([1.0], a)
        self.lp, self.lp2, self.hp_lp = _OnePole(), _OnePole(), _OnePole()
        self.a_tilt = 1 - math.exp(-2 * math.pi * v['tilt'] / sr)
        self.road_f = _Filt(*butter(2, [120, 900], 'bandpass', fs=sr))
        self.wind_f = _Filt(*butter(2, [500, 2500], 'bandpass', fs=sr))
        self.crack_f = _Filt(*butter(2, [1800, 5000], 'bandpass', fs=sr))
        self.crack_env = _Filt([1.0], [1.0, -math.exp(-1 / (sr * 0.006))])
        self.whine_ph = 0.0
        self.flutter = _Flutter(sr, *v['flutter'], self.rng) if 'flutter' in v else None
        self.live = _Live(v['live'], sr, self.rng) if 'live' in v else None
        # スピーカー向けの仕上げ
        self.sp_hp = _Filt(*butter(2, 110, 'highpass', fs=sr))
        self.sp_low = _Filt(*butter(2, 220, 'lowpass', fs=sr))
        self.sp_low_hp = _Filt(*butter(2, 180, 'highpass', fs=sr))
        self.lim_g = 1.0

    # ------------------------------------------------------------------ 運転の状態
    def set_input(self, pedal, brake, speed_frac, running=True):
        self.pedal_in = float(min(1.0, max(0.0, pedal)))
        self.brake_in = bool(brake)
        self.frac_in = float(min(1.2, max(0.0, speed_frac)))
        self.running = bool(running)

    def _wheel_rpm(self, g):
        return self.v['red'] * self.frac / self.v['gears'][g - 1]

    def _update_frac_stretch(self, dt, pedal):
        """上がるときはゆっくり伸ばし、実車速が落ちたら同じ割合ですぐ落とす (音の車速が実車速より低くても減速が聞こえる)"""
        v, st = self.v, self.v['stretch']
        # 実車速の細かい揺れ (±play) は無視する。無視しないと、下がりだけ拾って音がずるずる下がる
        ref0 = self.frac_ref
        lo, hi = self.frac_in - st['play'], self.frac_in + st['play']
        self.frac_ref = 0.0 if self.frac_in < 0.01 else max(0.0, min(hi, max(lo, ref0)))
        if self.frac_ref < ref0:
            down = self.frac * (1 - self.frac_ref / ref0)
            self.frac -= min(down, dt / v['frac_down_s'])
            return
        target = self.frac_in
        if pedal > 0.85 and self.frac_in > 0.5:
            target = max(target, 1.0)                    # 全開が続く間は、実車速が頭打ちでも最高音へ上げ続ける
        if self.frac > target:
            rate = 1 / v['frac_down_s'] if self.frac_in < 0.01 else st['relax']
            self.frac = max(target, self.frac - rate * dt)
        elif pedal > 0.05 and not self.brake_in:         # 踏んでいる間だけ伸ばす
            if self._wheel_rpm(1) < v['launch_rpm']:
                rate = st['clutch']
            else:
                rate = st['top'] if self.gear == len(v['gears']) else st['mid']
            self.frac = min(target, self.frac + rate * (0.4 + 0.6 * pedal) * dt)

    def _update(self, dt):
        v = self.v
        p_in = 0.0 if self.brake_in else self.pedal_in
        # 指令は速度制御で 30 Hz で揺れるので少しだけならす (踏むのは速く、戻すのは少しゆっくり)
        tau = 0.03 if p_in > self.pedal else 0.05
        self.pedal += (p_in - self.pedal) * (1 - math.exp(-dt / tau))
        pedal = self.pedal
        self.since_shift += dt
        # 実機は 1 秒前後で最高速に届くので、そのままだと 5 速まで一瞬で上がってしまう。音の車速は加速だけ遅らせる
        if 'stretch' in v:
            self._update_frac_stretch(dt, pedal)
        else:
            d = self.frac_in - self.frac
            self.frac += max(-dt / v['frac_down_s'], min(dt / v['frac_up_s'], d))

        # 戻した瞬間 (0.15 秒で 0.35 以上戻した・回転が高い) → アフターファイア
        self.lift_hist.append(pedal)
        if len(self.lift_hist) > max(1, int(0.15 / dt)):
            self.lift_hist.pop(0)
        if max(self.lift_hist) - pedal > 0.35 and self.rpm > 0.45 * v['red'] and self.pop_env < 0.5:
            self.pop_env = 1.0
            self.lift_hist = [pedal]

        # ギア: アクセル開度でシフトポイントを変える (踏んでいれば高回転まで引っ張る)
        n = len(v['gears'])
        up_at = v['red'] * (0.62 + 0.35 * pedal)
        if (self.gear < n and self._wheel_rpm(self.gear) > up_at and self.since_shift > v['shift_min_s']
                and self.cut_t <= 0):
            self.gear += 1
            self.since_shift = 0.0
            if pedal > 0.3:
                self.cut_t = v['shift_cut_s']
                self.pop_env = max(self.pop_env, 0.35)
        elif (self.gear > 1 and self._wheel_rpm(self.gear) < v['red'] * 0.42 and self._wheel_rpm(self.gear - 1) < v['red'] * 0.9
              and self.since_shift > v['down_min_s']):
            self.gear -= 1
            self.since_shift = 0.0
            if pedal < 0.4 and self.frac > 0.08:
                self.blip_t = v['blip_s']

        # 回転数の目標
        coupled = max(v['idle'], self._wheel_rpm(self.gear))
        if self._wheel_rpm(1) < v['launch_rpm']:
            # 低速・停車中は半クラッチ (または空ぶかし): 開度に応じて車速より先に回る
            free = v['idle'] + (v['launch_rpm'] - v['idle']) * pedal
            if self.frac < 0.01:
                free = v['idle'] + (v['red'] - v['idle']) * pedal ** 1.3      # 停車中の空ぶかしは上まで回す
            target = max(coupled, free)
        else:
            target = coupled
        thr = pedal
        if self.cut_t > 0:
            self.cut_t -= dt
            thr = 0.0
            target = min(target, self.rpm)
        if self.blip_t > 0:
            self.blip_t -= dt
            thr = max(thr, 0.75)
            target = max(target, coupled * 1.05)
        target = min(target, v['limiter'])

        # 回転の追従。車輪とつながっていれば速く、空回りなら吹け上がりの速さで
        if target > self.rpm:
            rate = v['rev_up'] * (0.25 + 0.75 * max(thr, 0.2))
            r = self.rpm + rate * dt
            if self.frac > 0.01 and self.cut_t <= 0:
                # 車輪とつながっている間は車輪が回転を引っ張る (吹け上がりの速さで頭打ちにしない)
                r = max(r, self.rpm + (min(coupled, target) - self.rpm) * (1 - math.exp(-dt / 0.04)))
            self.rpm = min(target, r)
        else:
            rate = v['rev_down'] * (1.0 if target <= coupled * 1.01 and self.frac > 0.01 else 0.7)
            self.rpm = max(target, self.rpm - max(rate * dt, (self.rpm - target) * (1 - math.exp(-dt / 0.06))))
        # レブリミッター: 当たると点火を間引く
        if self.rpm > v['limiter'] * 0.995 and thr > 0.5:
            self.rpm -= 350 * self.rng.random()
            thr *= 0.3

        # アクセルオフで回転が高い = エンジンブレーキ (燃焼が間引かれる)
        ov = 1.0 if (thr < 0.08 and self.rpm > 0.35 * v['red']) else 0.0
        self.overrun += (ov - self.overrun) * (1 - math.exp(-dt / 0.08))
        self.pop_env *= math.exp(-dt / 0.7)
        self.thr_eff = thr
        on_t = 1.0 if self.running else 0.0
        self.on += (on_t - self.on) * (1 - math.exp(-dt / 0.3))

    # ------------------------------------------------------------------ 音
    def render(self, n=BLOCK):
        dt = n / self.sr
        self._update(dt)
        v, sr, rng = self.v, self.sr, self.rng
        rpm, thr = self.rpm, self.thr_eff
        load = rpm / v['red']
        frac = min(1.0, self.frac)

        # 燃焼の間隔 (前のブロックの回転からなめらかにつなぐ)
        f0 = rpm / 60 * v['pulses']
        f0s = _ramp(self.prev_f0, f0, n, endpoint=False)
        self.prev_f0 = f0
        ph = self.phase + np.cumsum(f0s * (1 + v['wobble'] * self.wob) / sr)
        lv = self.live
        if lv:
            lv.step(dt)
        if lv:                                                       # 燃焼の時刻を 1 発ごとに揺らす (時間は戻さない)
            ph_true = ph[-1]
            ph = np.maximum.accumulate(ph + lv.p['jit'] * lv.noise(lv.jit_f, n))
            if lv.ph_last is not None:
                ph = np.maximum(ph, lv.ph_last)
        cross = np.nonzero(np.floor(ph[1:]) > np.floor(ph[:-1]))[0] + 1
        if (ph[0] >= 1.0 and math.floor(self.phase) < 1.0) if not lv else (lv.ph_last is not None and math.floor(ph[0]) > math.floor(lv.ph_last)):
            cross = np.concatenate([[0], cross])
        amps = np.empty(len(cross))
        jitter = v['rasp'] * (1.0 - 0.65 * load)
        skip_p = 0.45 * self.overrun * (1.0 - 0.4 * load)          # アクセルオフは燃焼が抜ける
        low = max(0.0, min(1.0, 1.0 - (rpm - v['idle']) / 2500.0)) * (1.0 - thr)   # アイドル付近ほど 1
        skip_p += v.get('idle_miss', 0.0) * low * low                # アイドルも燃焼が抜けてバラつく (荒い方だけ)
        for i in range(len(cross)):
            k = self.event % v['cycle']
            self.event += 1
            a = 1 + v['rasp'] * v.get('bias', 1.0) * BIAS[k % 4] + jitter * 0.5 * (2 * rng.random() - 1)
            if lv:
                a *= lv.pulse_amp(k)
            if skip_p > 0 and rng.random() < skip_p:
                a *= 0.12 + 0.25 * rng.random()
            if self.pop_env > 0.05 and rng.random() < 0.35 * self.pop_env:
                a += v.get('pop', 1.0) * 3.5 * self.pop_env * (0.5 + 0.5 * rng.random())          # アフターファイアの「パン」
            amps[i] = a
            self.wob += (2 * rng.random() - 1 - self.wob) * 0.15
        seg = np.searchsorted(cross, np.arange(n), side='right')        # 各サンプルが何番目の燃焼の後か
        amp_s = np.concatenate([[self.amp], amps])[seg]
        if len(amps):
            self.amp = amps[-1]
        if lv:
            base = math.floor(ph_true)
            self.phase = ph_true - base
            lv.ph_last = ph[-1] - base
        else:
            self.phase = ph[-1] - math.floor(ph[-1])
        since = (ph - np.floor(ph)) / np.maximum(f0s, 1.0)
        tau = 1 / (max(f0, 1.0) * v['sharp'] * (0.7 + 0.6 * thr))
        grit = v['rasp'] * v.get('grit', 0.35) * (1.0 - 0.85 * load) * (1 + 1.5 * self.overrun)
        x = amp_s * np.exp(-since / tau) * (1 + grit * (2 * rng.random(n) - 1))

        # 共鳴 → 排気管 → 歪み → 高域の落とし方 (元の式と同じ流れ)
        hp = self.hp(x)
        if 'hp_red' in v:                                                  # 回転に比例して低域を切る (高回転ほど甲高く、アイドルは丸く)
            hp = hp - self.hp_lp(hp, 1 - math.exp(-2 * math.pi * v['hp_red'] * load / sr))
        f = v['direct'] * hp
        for k in range(3):
            f = f + v['form_gain'][k] * self.bp[k](hp)
        p = self.pipe(f)
        drive = 1 + v['drive'] * (0.3 + 0.7 * thr)
        sat = np.tanh(drive * p) / math.tanh(drive)
        cut_lo = v.get('cut_lo', 1800.0)
        cut = cut_lo + (v['cut_hi'] - cut_lo) * max(0.0, min(1.0, 0.4 * thr + 0.6 * load))
        cut *= 1.0 - 0.35 * self.overrun                                   # エンジンブレーキ中はこもる
        lp = self.lp(sat, 1 - math.exp(-2 * math.pi * cut / sr))
        lp2 = self.lp2(lp, self.a_tilt)
        if lv:
            # 燃焼に合わせて噴く雑音 (歪みの後に足すので、倍音に埋もれない)。強さは燃焼ごとの強さに従う
            puff = amp_s * np.exp(-since * np.maximum(f0s, 1.0) / lv.p['burst_tau'])
            lp2 = lp2 + lv.p['burst'] * lv.dirt * (0.35 + 0.65 * thr) * puff * lv.noise(lv.burst_f, n) + lv.p['body'] * lv.body_f(hp)
            lp2 = lp2 * np.maximum(0.05, 1 + min(0.5, lv.p['rough'] * lv.dirt) * lv.noise(lv.rough_f, n) + lv.p['gust'] * lv.noise(lv.gust_f, n))
        eng_amp = v['level'] * (0.12 + 0.30 * thr) * (0.55 + 0.45 * load) * (1 - 0.25 * self.overrun) * self.on
        eng = lp2 * _ramp(self.prev_eng_amp, eng_amp, n)
        self.prev_eng_amp = eng_amp
        if self.flutter:
            eng = self.flutter(eng)
        if lv:
            eng = lv.reverb(eng * _ramp(lv.lvl_last, lv.lvl, n))

        # アフターファイアの「パチパチ」(まばらな破裂音)
        crack = 0.0
        if not lv or v.get('crackle', 1.0) > 0:                            # 鳴らさない音色では計算を省く (raw は乱数の順番を保つため残す)
            rate = v.get('crackle', 1.0) * (40.0 * self.pop_env + 12.0 * self.overrun * load)
            imp = (rng.random(n) < rate / sr) * (0.5 + rng.random(n))
            crack = self.crack_f(self.crack_env(imp) * (2 * rng.random(n) - 1)) * 0.5 * self.on

        # 走行音 (路面・風) とギアの唸り
        nz = 2 * rng.random(n) - 1
        road_amp = 0.10 * min(1.0, frac * 1.4)
        wind_amp = 0.10 * v['wind'] * frac * frac
        road = self.road_f(nz) * _ramp(self.prev_road, road_amp, n)
        wind = self.wind_f(nz) * _ramp(self.prev_wind, wind_amp, n)
        self.prev_road, self.prev_wind = road_amp, wind_amp
        whine = 0.0
        if v['whine'] > 0:
            wf = rpm / 60 * 23
            wph = self.whine_ph + np.cumsum(np.full(n, wf / sr))
            self.whine_ph = wph[-1] % 1.0
            whine = np.sin(2 * np.pi * wph) * v['whine'] * load * (0.4 + 0.6 * thr) * self.on

        y = eng + crack + road * 3 + wind + whine
        return self._finish(y)

    def _finish(self, y):
        """スピーカーに合わせた仕上げと音量。small: 小型スピーカー (110 Hz 以下を切り、低域の倍音で補う)、full: そのまま"""
        if self.speaker == 'small':
            low = self.sp_low(y)
            harm = self.sp_low_hp(np.abs(low) * 2.0)          # 整流で 2 倍の周波数の倍音を作る (低音が出なくても低く聞こえる)
            y = self.sp_hp(y) + 0.6 * harm
        y = y * (self.live.p['out'] if self.live else 2.2) * self.volume
        if self.live:
            return self.live.limit(y)
        # リミッター: 0.8 を超えそうならすぐ下げ、ゆっくり戻す
        peak = float(np.max(np.abs(y))) if len(y) else 0.0
        g_t = min(1.0, 0.8 / peak) if peak > 1e-9 else 1.0
        g0 = self.lim_g
        g1 = g_t if g_t < g0 else g0 + (g_t - g0) * (1 - math.exp(-len(y) / self.sr / 0.25))
        self.lim_g = g1
        y = y * _ramp(g0, g1, len(y)) if g1 < g0 else y * g1
        return np.tanh(y * 1.1) / 1.1


class StartSet:
    """スタート位置に置かれたかを、待機中 (指令が disarm) の車体の傾きだけで見分ける。2026-12-27

    運ぶと 3 秒の間に傾きが carry_rad 以上動き、置くと set_s 秒の間 still_rad 以内で止まる。発進 (待機が終わる) か、また運ばれたら取り消す。
    11/8 予選の録画では、運んでいる間 0.18〜0.47 rad、置いた後 0.01 rad 以下、走行中 0.16 rad 以下
    """

    def __init__(self, carry_rad=0.17, still_rad=0.02, set_s=2.0):
        self.carry, self.still, self.set_s = carry_rad, still_rad, set_s
        self.h = []                                                  # (時刻, 傾き) 直近 3 秒、20 Hz に間引く
        self.carried = self.is_set = False

    def update(self, t, standby, pitch):
        if not standby:
            self.h, self.carried, self.is_set = [], False, False
            return False
        if self.h and t - self.h[-1][0] < 0.05:
            return self.is_set
        self.h = [q for q in self.h if t - q[0] < 3.0] + [(t, pitch)]
        v = [q[1] for q in self.h]
        if max(v) - min(v) > self.carry:
            self.carried, self.is_set = True, False
        elif self.carried and t - self.h[0][0] >= self.set_s:
            r = [q[1] for q in self.h if t - q[0] <= self.set_s]
            if max(r) - min(r) < self.still:
                self.carried, self.is_set = False, True
        return self.is_set


class IdleRev:
    """自動の空ぶかし (音だけ。車への指令には関わらない)。鳴らしてよいときだけ step() を呼び、それ以外は reset()。2026-12-27

    step() に実際の開度と車速を入れると、音に使う開度を返す。止まって after_s 秒たったら 1〜3 回あおり、gap_s の間休むのを繰り返す。
    アクセルが入るか動き出したら、その場でやめて実際の開度を返す
    """

    def __init__(self, after_s=1.0, gap_s=(1.5, 4.0), seed=None):
        self.after, self.gap = after_s, gap_s
        self.rng = np.random.default_rng(seed)
        self.still = 0.0
        self.plan = []                                               # [(秒, 開度), ...] の残り

    def reset(self):
        self.still, self.plan = 0.0, []

    def step(self, dt, pedal, speed_frac):
        if pedal > 0.03 or speed_frac > 0.01:
            self.still, self.plan = 0.0, []
            return pedal
        self.still += dt
        if self.still < self.after:
            return pedal
        if not self.plan:
            r = self.rng
            for _ in range(int(r.integers(1, 4))):
                self.plan += [[r.uniform(0.16, 0.32), r.uniform(0.5, 0.85)], [r.uniform(0.30, 0.60), 0.0]]
            self.plan.append([r.uniform(*self.gap), 0.0])
        seg = self.plan[0]
        seg[0] -= dt
        if seg[0] <= 0:
            self.plan.pop(0)
        return seg[1]


# ---------------------------------------------------------------------- 聴いて確かめる用
def scenario(sr=SR, seconds=34.0, max_throttle=0.38, speed_full=3.0):
    """実機の車速の見積もり (hw_params の lag の式) で走らせ、(時刻, 開度, ブレーキ, 車速) の列を作る"""
    try:
        from minicar_common.wheel_speed_model import ThrottleSpeedModel
    except ImportError:
        from wheel_speed_model import ThrottleSpeedModel
    car = ThrottleSpeedModel(kind='lag', gain=9.0, offset=0.045, v_max=3.05, coast_decel=0.6, brake_gain=3.5)
    dt = BLOCK / sr
    out = []
    for i in range(int(seconds / dt)):
        t = i * dt
        if t < 2.0:
            pedal, brake = 0.0, False                                   # アイドル
        elif t < 5.0:
            pedal, brake = (0.7 if (t % 1.0) < 0.25 else 0.0), False    # 車輪を浮かせて空ぶかし 3 回 (車速 0)
            out.append((t, pedal, brake, 0.0))
            continue
        elif t < 6.0:
            pedal, brake = 0.0, False
        elif t < 12.0:
            pedal, brake = 1.0, False                                   # 全開で発進 → 最高速
        elif t < 14.0:
            pedal, brake = 0.0, False                                   # アクセルオフ (アフターファイア)
        elif t < 15.5:
            pedal, brake = 0.0, True                                    # ブレーキ (シフトダウンのブリッピング)
        elif t < 19.0:
            pedal, brake = 0.75, False                                  # 立ち上がり
        elif t < 25.0:
            pedal, brake = 0.55 + 0.1 * math.sin(2 * math.pi * 1.7 * t), False   # 速度制御で揺れる巡航
        elif t < 26.5:
            pedal, brake = 0.0, True
        elif t < 31.0:
            pedal, brake = 1.0, False                                   # 再加速
        else:
            pedal, brake = 0.0, False
        thr = -0.3 if brake else pedal * max_throttle
        vel = car.step(thr, 0.0, dt)
        out.append((t, pedal, brake, max(0.0, vel) / speed_full))
    return out


def render_scenario(sr=SR, **kw):
    syn = EngineSynth(sr, **kw)
    blocks = []
    for _, pedal, brake, frac in scenario(sr):
        syn.set_input(pedal, brake, frac)
        blocks.append(syn.render(BLOCK))
    return np.concatenate(blocks)


def write_wav(path, x, sr=SR):
    import wave
    x = np.clip(x, -1, 1)
    with wave.open(path, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(sr)
        w.writeframes((x * 32767).astype('<i2').tobytes())


def main():
    import argparse
    import time
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/tmp/787b_rt.wav')
    ap.add_argument('--speaker', default='small', choices=['small', 'full'])
    ap.add_argument('--voice', default='b787_live', choices=list(VOICES))
    a = ap.parse_args()
    t0 = time.time()
    x = render_scenario(speaker=a.speaker, voice=a.voice)
    el = time.time() - t0
    write_wav(a.out, x)
    print(f'wrote {a.out} ({len(x) / SR:.1f} s, 合成 {el:.2f} s = 実時間の {100 * el / (len(x) / SR):.1f} %、'
          f'最大 {np.abs(x).max():.2f})')


if __name__ == '__main__':
    main()
