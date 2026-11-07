"""後退させない守り (2026-11-05)。ESC は「ブレーキ → 中立 → マイナス」で後退に入る (2 度押し)。FW はマイナスが 1.2 s 続くと後退に入る。
11/5 20:08 shuttle_run: ブレーキ 0.35 s → 中立 1 s → 終わりの処理が古い速度を信じて -0.8 を 1 s → 車が 1 s バックした。
規則: マイナスは「直前の非マイナスの指令が前進 (>= FWD_MIN)」のときだけ、続けて最長 MAX_NEG_S まで。
      一度ブレーキを離した・中立にしたら、FWD_HOLD_S 以上前進するまでマイナスは出さない (0 にする)。"""
import time

FWD_MIN = 0.08        # これ以上を「前進の指令」とみなす (0.045 付近は ESC の不感帯で中立と同じ)
MAX_NEG_S = 1.0       # マイナスを続けてよい最長 (FW は 1.2 s で後退)
FWD_HOLD_S = 0.3      # ブレーキの資格を取り戻すのに要る前進の時間


class NoReverse:
    def __init__(self):
        self.armed = False        # ブレーキしてよいか (前進のあと)
        self.t_fwd0 = None        # 前進が始まった時刻
        self.t_neg0 = None        # マイナスが始まった時刻
        self.n_blocked = 0

    def filter(self, thr, now=None):
        now = time.monotonic() if now is None else now
        if thr >= FWD_MIN:
            if self.t_fwd0 is None: self.t_fwd0 = now
            if now - self.t_fwd0 >= FWD_HOLD_S or self.armed: self.armed = True
            self.t_neg0 = None
            return thr
        if thr < 0:
            if not self.armed:
                self.n_blocked += 1; self.t_fwd0 = None; return 0.0
            if self.t_neg0 is None: self.t_neg0 = now
            if now - self.t_neg0 > MAX_NEG_S:
                self.armed = False; self.t_neg0 = None; self.t_fwd0 = None; self.n_blocked += 1
                return 0.0
            return thr
        # 0 <= thr < FWD_MIN: 中立。ブレーキ中だったならここで資格を失う
        if self.t_neg0 is not None: self.armed = False
        self.t_neg0 = None; self.t_fwd0 = None
        return thr
