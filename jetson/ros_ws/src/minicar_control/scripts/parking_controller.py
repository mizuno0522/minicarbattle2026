#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
駐車チャレンジ コントローラ (⑧ 決勝ラウンドのみ / ボーナス +2周)。

レギュレーション (△3 解説⑧):
  - 3分経過後、1分以内にスタート位置と同じ番号の駐車枠へ入れる
  - 駐車モードへは自動で切り替わること
  - 駐車時、駆動モーターは自律停止していること (持ち上げ確認あり)
  - **駐車枠へのアプローチでは、逆走不可、バックのみ可** (頭から入れると駐車にならない)
  - 枠内・線上は OK、枠外は NG、壁への接触は OK
  - 駐車チャレンジ中に他車と衝突した際は手動復帰可 (ペナルティなし)

✎ 2026-09-28: カメラで枠を探す方式から、**地図と自己位置でのバック駐車** に作り直した。
目標の枠はスタート位置で決まり (race_manager の /parking/target_slot)、枠の位置は地図で分かっている。
sim でカメラ方式を一度も通せておらず (sim の車両スタックが駐車のノードを起動していなかった)、
実機のテープの色の見え方にも依らない方がよい。

枠 (奥行き 50 cm × 長さ 124 cm) は下辺のピットに x 方向へ 3 つ並び、奥 (y 0) と両端に仕切りの壁、北が開いている。
車は L1 (y ≈ 1.2) を東へ走ってくる。**枠の長手に沿って横向き (東向き) に止める** (縦列駐車)。
縦向き (北向き) では奥行き 50 cm に全長 47 cm を入れることになり、前後の余裕が 3 cm しかない。
横向きなら前後 77 cm・左右 28 cm 余る。
  LANE      枠の手前で BT から引き継ぎ、車線に沿って前進し、停止点で止まる
  STOP      止まるのを待つ
  PRESET    後退の舵を切っておく
  REVERSE   後退の S 字 (右へ θ → 左へ θ、半径 turn_radius_m) で L1 から枠の中へ横に寄せ、東向きのまま止まる。
            経路を後退の Pure Pursuit で追う
  FIX       枠の手前で下がれないまま同じ所で待つのをくり返したら、少し前へ出て向きを東へ戻し、後退をやり直す
  SETTLE    後軸が終点に着いた・後ろの超音波が仕切りを見た・下がれなくなった で止め、静定を待つ
  DONE      ESC をディスアーム (自律停止) して完了を通知
経路の寸法は車体 (全長 0.47 m・後軸から前 0.32 / 後ろ 0.15、幅 0.22) の掃く範囲を計算して決めた
(2026-09-28): 終点の後軸 y 0.26 (車体 y 0.15〜0.37)、x は枠の中心 −0.23、半径 0.55 m で、
途中で車体が壁に最も近づくのが 0.13 m、止まった後の枠内の余裕が 0.13 m (どちらも最大になる所)。

BT は駐車のフェーズでも、枠の手前に来るまでは通常走行 (MPPI) を続ける (/behavior/parking_ready)。
駐車に入った瞬間の位置はコースのどこでもあり得るので、ここまで低速で走ると 1 分に間に合わない。
"""

import math

from rclpy.qos import (QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy,
                       QoSDurabilityPolicy)
from std_msgs.msg import Bool, String, UInt8
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range

from minicar_msgs.msg import RaceStatus

from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_PARKING)


ST_LANE, ST_STOP, ST_PRESET, ST_REVERSE, ST_SETTLE, ST_DONE, ST_HOLD, ST_FIX = range(8)
ST_NAMES = {ST_LANE: 'LANE', ST_STOP: 'STOP', ST_PRESET: 'PRESET',
            ST_REVERSE: 'REVERSE', ST_SETTLE: 'SETTLE', ST_DONE: 'DONE', ST_HOLD: 'HOLD', ST_FIX: 'FIX'}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pursuit_curvature(px, py, x, y, yaw):
    """点 (px, py) を通り、車体の向きの直線に接する円の曲率 (前進・後退で同じ式)。"""
    c, s = math.cos(yaw), math.sin(yaw)
    lx = (px - x) * c + (py - y) * s
    ly = -(px - x) * s + (py - y) * c
    d2 = lx * lx + ly * ly
    return 2.0 * ly / d2 if d2 > 1e-6 else 0.0


class ParkingController(ControllerBase):

    def __init__(self):
        super().__init__('parking_controller', 'parking',
                         PRIORITY_PARKING, rate_hz=30.0)
        d = self.declare_parameter
        # --- 枠の地図 (course.py の PARKING_SLOTS と同じ。10/10 に実測して直す) ---
        d('slot_center_x_m', [2.48, 3.72, 4.96])   # P1 / P2 / P3
        d('slot_back_y_m', 0.0)                    # 奥の壁
        d('lane_y_m', 1.20)                        # L1 の車線中央
        # --- 形 ---
        d('turn_radius_m', 0.55)       # 後退の S 字の半径 (最小 0.47 m に余裕)
        d('end_y_m', 0.26)             # 止める後軸の y (車体 y 0.15〜0.37)
        d('end_dx_m', -0.23)           # 止める後軸の x (枠の中心から。車体は後軸より前が長いので西へ寄せる)
        d('wheelbase_m', 0.21)
        d('max_steer_rad', 0.42)
        d('steer_norm_per_rad', 2.38)
        # --- 速さ ---
        d('lane_speed_mps', 0.8)
        d('lane_decel_mps2', 2.5)      # 停止点までに止まる減速度
        # 減速の応答の遅れ [s]。停止点までの残りから「今の速さ × 遅れ」を引いてからブレーキを掛け始める。
        # ✎ 2026-09-30: 2.5 m/s 前後で引き継ぐと、停止点を 0.22〜0.39 m 行き過ぎていた
        d('lane_brake_lag_s', 0.35)
        # ✎ 2026-09-29: 一定 0.30 m/s では S 字 (約 1.6 m) に 5 s 以上かかっていた (動画の分析の課題 4)。
        # 最高 0.5 m/s で下がり、終点までの残りに合わせて reverse_min_speed_mps まで落とす
        d('reverse_speed_mps', 0.50)
        d('reverse_min_speed_mps', 0.18)
        d('reverse_decel_mps2', 0.40)
        # S 字の後半 (変曲点から後) の後退の上限。切り返しで舵が追いつかず枠の奥の壁まで下がりすぎた (✎ 2026-09-30、
        # 0.5 m/s で 16 回中 4 回。一定 0.30 m/s の頃は一度も無かった)
        d('reverse_second_speed_mps', 0.30)
        d('lookahead_fwd_m', 0.6)
        d('lookahead_rev_m', 0.30)
        # --- 引き継ぎの範囲 (停止点からの手前距離) ---
        d('ready_from_m', 3.5)
        d('ready_to_m', 1.2)           # 2 m/s から 2.5 m/s² で止まれる距離 0.8 m + 余裕
        d('ready_max_yaw_rad', 0.6)
        d('ready_lane_band_m', 0.4)
        # --- 止める条件 ---
        d('rear_stop_m', 0.05)         # 後ろの超音波 (枠の奥で、壁に着いたとみなす)
        # 前進 (LANE) で前の超音波がこれより近いと止まって待つ (他の車)。バンパーの間が 0.8 m 空いていれば、前の車が
        # 枠の前から後退の S 字で入るとき後ろの超音波が塞がらず (rear_hold)、S 字の途中でも 0.29 m 以上離れている。
        # ✎ 2026-09-30: 0.80 → 1.10。sim の超音波は後軸から測る (実機はバンパー、差 0.30 m) ので、0.80 ではバンパーの間が
        # 約 0.4 m になり、前の車の後退と互いに待って 2 台とも駐車タイムアウトになった (夜間 66 本中 13 本)
        d('front_stop_m', 1.10)
        d('max_end_shift_m', 0.50)
        # 前の車に近すぎる (front_stop − backoff_margin 未満) まま backoff_wait_s 止まっていたら、まっすぐ下がって空ける
        # (✎ 2026-09-30: 後ろの車が 2 m/s 近くで駐車に入って前の車の真後ろで止まり、前の車は後ろが近くて後退できず、
        # 互いに待って 45 s でタイムアウトした)
        d('backoff_margin_m', 0.25)
        d('backoff_wait_s', 1.0)
        d('backoff_max_m', 0.60)
        d('backoff_speed_mps', 0.20)
        # 前の車を待つのは front_wait_max_s まで。過ぎたら一度記録して、前が front_creep_stop_m より近くなるまでゆっくり (0.15 m/s) 進む。
        # ✎ 2026-10-06: 斜め前を通った PP を前の超音波が拾って待ちに入り、その車が隣の枠に入ったあとも前が 1.1 m 未満のまま
        # 40 s 動かず駐車失敗 (3 台戦 valO 018 の黄)。待っている理由が記録に残らなかった
        d('front_wait_max_s', 8.0)
        d('front_creep_stop_m', 0.35)
        # 後退を始める前に、後ろから車が近づいている (後ろの超音波が rear_start_m 未満で 0.5 s に 0.1 m 以上縮む) 間は待つ
        # (最長 hold_s)。S 字の前半は車の前が L1 の車線側へ振れ、横を通り過ぎる車と当たった (✎ 2026-09-30)
        d('rear_start_m', 1.2)     # 停止点を行き過ぎたら、そのぶん止める位置を東へずらす上限 (枠 1.24 m・車 0.40 m)
        d('rear_hold_m', 0.15)         # 枠の奥以外で後ろがこれより近いと止まって待つ (他の車)
        d('hold_s', 3.0)               # 待つ上限 (過ぎたら後退を続ける)
        d('stall_speed_mps', 0.03)
        # 枠の手前で下がれない (後ろの角が奥の壁に着いた・向きが崩れた) まま HOLD → REVERSE を同じ所でくり返したら、
        # fix_after 回目 (向きが fix_yaw_rad 以上崩れていれば 1 回目) に前へ fix_max_m まで出て向きを東へ戻し、後退をやり直す。
        # ✎ 2026-10-04: S 字の前半で向きが 73 度まで回り、後軸 (2.89, 0.23)・向き 26 度で後ろの角が奥の壁に着いて
        # 「下がれない → 待つ」を 40 s くり返し、駐車タイムアウト (3 台戦 valI 008 の青)
        d('fix_after', 2)
        d('fix_yaw_rad', 0.2)
        d('fix_max_m', 0.35)
        d('fix_speed_mps', 0.20)
        d('fix_front_min_m', 0.35)     # 前の超音波がこれより近いと前へ出ない
        # 止まった姿勢が終点からずれていたら (向きが done_yaw_rad 以上・車体の前後が目標の枠 (中心 ±slot_half_width_m) から
        # done_margin_m 以内に入っていない・後軸の y が終点より done_dy_m 以上手前 = 車の前が枠から出る)、完了にせず
        # 前へ出て直してやり直す (最大 redo_max 回。超えたらそのまま完了)。SETTLE の終わりにも見直す (位置の推定の飛び)
        # ✎ 2026-10-06: 駐車のサロゲート (推定が後退の途中で 1〜3 s 遅れる) で、向き 50〜66 度のまま奥の壁に着いたのを
        # 「奥の壁に着いた」で完了にしていた。valP 015 では位置が 1.3 m 飛んだあと隣の枠で完了した
        d('done_yaw_rad', 0.25)
        # ✎ 2026-10-07: 前後は終点でなく枠で見る。終点で見ると (後軸が終点より 0.20 m 奥で不可)、停止点を行き過ぎて終点を
        # 東へ 0.5 m ずらした駐車で、枠に入っていたのにやり直し、3 回目に隣の枠で完了した (valC2 008 の黄)
        d('slot_half_width_m', 0.62)
        d('body_rear_m', 0.15)         # 後軸から車体の後端
        d('body_front_m', 0.32)        # 後軸から車体の前端
        d('done_margin_m', 0.03)
        d('done_dy_m', 0.08)
        d('redo_max', 3)
        d('diag_hold_max', 2)
        d('settle_doubt_max_s', 3.0)   # 自己位置が疑わしい (/fusion/loc_doubt) 間は完了を待つ上限 (解けたら姿勢を見直す)
        d('stall_time_s', 0.6)
        d('stall_from_s', 1.0)         # 後退を始めてこの時間は「下がれない」とみなさない (実機は Nano が先に 1.2 秒ブレーキを掛ける)
        d('stop_speed_mps', 0.05)
        d('preset_s', 0.3)
        d('settle_time_s', 0.8)
        d('total_timeout_s', 45.0)     # 引き継いでから (駐車フェーズ 60 s の内側)
        g = lambda n: self.get_parameter(n).value
        self.slot_cx = [float(v) for v in g('slot_center_x_m')]
        self.back_y = float(g('slot_back_y_m'))
        self.lane_y = float(g('lane_y_m'))
        self.R = float(g('turn_radius_m'))
        self.end_y = float(g('end_y_m'))
        self.end_dx = float(g('end_dx_m'))
        self.max_end_shift = float(g('max_end_shift_m'))
        self.end_shift = 0.0
        self.L = float(g('wheelbase_m'))
        self.max_steer = float(g('max_steer_rad'))
        self.steer_scale = float(g('steer_norm_per_rad'))
        self.v_lane = float(g('lane_speed_mps'))
        self.a_dec = float(g('lane_decel_mps2'))
        self.brake_lag = float(g('lane_brake_lag_s'))
        self.v_rev = float(g('reverse_speed_mps'))
        self.v_rev_min = float(g('reverse_min_speed_mps'))
        self.a_rev = float(g('reverse_decel_mps2'))
        self.v_rev2 = float(g('reverse_second_speed_mps'))
        self.i_mid = 0
        self.ld_fwd = float(g('lookahead_fwd_m'))
        self.ld_rev = float(g('lookahead_rev_m'))
        self.ready_from = float(g('ready_from_m'))
        self.ready_to = float(g('ready_to_m'))
        self.ready_yaw = float(g('ready_max_yaw_rad'))
        self.ready_band = float(g('ready_lane_band_m'))
        self.rear_stop = float(g('rear_stop_m'))
        self.front_stop = float(g('front_stop_m'))
        self.rear_start = float(g('rear_start_m'))
        self._rear_hist = []
        self.backoff_margin = float(g('backoff_margin_m'))
        self.backoff_wait = float(g('backoff_wait_s'))
        self.backoff_max = float(g('backoff_max_m'))
        self.backoff_v = float(g('backoff_speed_mps'))
        self._t_close = None
        self._backoff_x0 = None
        self.front_wait_max = float(g('front_wait_max_s'))
        self.front_creep_stop = float(g('front_creep_stop_m'))
        self._t_front_wait = None
        self.rear_hold = float(g('rear_hold_m'))
        self.hold_s = float(g('hold_s'))
        self.stall_v = float(g('stall_speed_mps'))
        self.fix_after = int(g('fix_after'))
        self.fix_yaw = float(g('fix_yaw_rad'))
        self.fix_max = float(g('fix_max_m'))
        self.fix_v = float(g('fix_speed_mps'))
        self.fix_front_min = float(g('fix_front_min_m'))
        self.done_yaw = float(g('done_yaw_rad'))
        self.slot_half = float(g('slot_half_width_m'))
        self.body_rear = float(g('body_rear_m'))
        self.body_front = float(g('body_front_m'))
        self.done_margin = float(g('done_margin_m'))
        self.done_dy = float(g('done_dy_m'))
        self.settle_doubt_max = float(g('settle_doubt_max_s'))
        self.diag_hold_max = int(g('diag_hold_max'))
        self._t_doubt_end = -1e9
        self.redo_max = int(g('redo_max'))
        self._redo_n = 0
        self._fix_to_x = None
        self._hold_n = 0
        self._hold_xy = None
        self._fix_xy = None
        self.stall_t = float(g('stall_time_s'))
        self.stall_from = float(g('stall_from_s'))
        self.stop_v = float(g('stop_speed_mps'))
        self.preset_t = float(g('preset_s'))
        self.settle_t = float(g('settle_time_s'))
        self.total_timeout = float(g('total_timeout_s'))

        # --- 入力 ---
        self.pose = None            # (x, y, yaw)
        self.speed = 0.0
        self.rear = float('inf')
        self.rear_sonar = float('inf')
        self.rear_diag = [float('inf'), float('inf')]
        # 後ろの斜めの ToF だけが近いまま同じ所で diag_hold_max 回待ったら、この駐車では斜めの ToF を使わない
        # (✎ 2026-10-08: 斜めの ToF が隣の枠の車を 0.02〜0.15 m に見たまま「後ろに何か、待つ」をくり返して
        # 駐車タイムアウト、3 台戦 20 本で 35 度 2 回・45 度 3 回。真後ろの超音波は空いていた)
        self._diag_off = False
        self._diag_hold_n = 0
        self._diag_hold_xy = None
        self.front = float('inf')
        self.loc_doubt = False
        self.slot = 1
        self.phase = RaceStatus.PHASE_IDLE

        # --- 状態 (駐車フェーズの間は保つ。脱出などで一度外れても続きから) ---
        self.engaged = False
        self.state = ST_LANE
        self.t_state = 0.0
        self.t_engage = 0.0
        self.t_stall = None
        self.path = []
        self.i_end = 0              # path の終点 (これより後は追従点のための延長)

        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=QoSReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        # 自己位置と後ろの超音波は駐車のフェーズの間だけ購読する (✎ 2026-09-28、CPU 対策。
        # 予選とレース中の 3 分は要らない)。cb_status がフェーズに合わせて開け閉めする
        self._sensor_qos = sensor_qos
        self._phase_subs = []
        self.create_subscription(UInt8, '/parking/target_slot', self.cb_slot, latched)
        self.create_subscription(RaceStatus, '/race_status', self.cb_status, 10)

        self.pub_done = self.create_publisher(Bool, '/behavior/parking_done', 10)
        self.pub_ready = self.create_publisher(Bool, '/behavior/parking_ready', 10)
        self.pub_state = self.create_publisher(String, '/behavior/parking_state', 10)
        self.create_timer(0.1, self.publish_ready)

    # -----------------------------------------------------------------
    def cb_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        self.speed = msg.twist.twist.linear.x

    def cb_doubt(self, msg: Bool):
        if self.loc_doubt and not msg.data:
            self._t_doubt_end = self._now()
        self.loc_doubt = bool(msg.data)

    def _update_rear(self):
        self.rear = min([self.rear_sonar] + ([] if self._diag_off else self.rear_diag))

    def _cb_diag(self, i, msg):
        self.rear_diag[i] = msg.range
        self._update_rear()

    def cb_rear(self, msg):
        self.rear_sonar = msg.range
        self._update_rear()
        now = self._now()
        self._rear_hist.append((now, self.rear))
        while self._rear_hist and now - self._rear_hist[0][0] > 0.6:
            self._rear_hist.pop(0)

    def _rear_approaching(self):
        """後ろから何かが近づいているか (rear_start_m 未満で、0.5 s に 0.1 m 以上縮んだ)。"""
        if not (math.isfinite(self.rear) and self.rear < self.rear_start) or len(self._rear_hist) < 2:
            return False
        old = [r for t, r in self._rear_hist if self._rear_hist[-1][0] - t >= 0.4]
        return bool(old) and math.isfinite(old[-1]) and old[-1] - self.rear > 0.1

    def cb_slot(self, msg: UInt8):
        if 1 <= msg.data <= len(self.slot_cx):
            self.slot = int(msg.data)

    def cb_status(self, msg: RaceStatus):
        if msg.phase != RaceStatus.PHASE_PARKING and self.phase == RaceStatus.PHASE_PARKING:
            self.engaged = False          # 次の駐車フェーズは最初から
            self.state = ST_LANE
        parking = msg.phase == RaceStatus.PHASE_PARKING
        if parking and not self._phase_subs:
            self._phase_subs = [
                self.create_subscription(Odometry, '/fusion/odom', self.cb_odom, 20),
                self.create_subscription(Range, '/sensors/sonar_rear', self.cb_rear, self._sensor_qos),
                self.create_subscription(Range, '/sensors/sonar_front',
                                         lambda m: setattr(self, 'front', m.range), self._sensor_qos),
                # 後ろの左右の斜めの ToF (あれば。✎ 2026-10-01): S 字で後ろの角が先に近づく隣の車・壁
                self.create_subscription(Range, '/sensors/tof_rl', lambda m: self._cb_diag(0, m), self._sensor_qos),
                self.create_subscription(Range, '/sensors/tof_rr', lambda m: self._cb_diag(1, m), self._sensor_qos),
                self.create_subscription(Bool, '/fusion/loc_doubt', self.cb_doubt, 10)]
        elif not parking and self._phase_subs and msg.phase != RaceStatus.PHASE_FINISHED:
            for s in self._phase_subs:
                self.destroy_subscription(s)
            self._phase_subs = []
            self.pose = None
        self.phase = msg.phase

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- 形 ---------------------------------------------------------
    def _cx(self):
        return self.slot_cx[self.slot - 1]

    def _theta(self):
        """S 字の片側の曲がる角: 横の寄せ = 2R(1 - cos θ)。"""
        c = 1.0 - (self.lane_y - self.end_y) / (2.0 * self.R)
        return math.acos(max(-1.0, min(1.0, c)))

    def _x_end(self):
        return self._cx() + self.end_dx + self.end_shift

    def _x_stop(self):
        """前進で止まる点 (後退の S 字の始まり) = 終点 + 2R sin θ。"""
        return self._x_end() + 2.0 * self.R * math.sin(self._theta())

    def _make_path(self):
        """
        後退の経路 (後軸)。終点 (x_end, end_y) 東向きの手前は左へ曲がる円弧 (中心は北)、
        その前は変曲点について点対称な右へ曲がる円弧 (中心は南 = 停止点の真南)。
        """
        R, th = self.R, self._theta()
        xe, ye = self._x_end(), self.end_y
        n = 30
        second = [(xe + R * math.cos(a), ye + R + R * math.sin(a))
                  for a in (-math.pi / 2 + th * (1 - k / n) for k in range(n + 1))]  # 変曲点 → 終点
        mx, my = second[0]
        first = [(2 * mx - x, 2 * my - y) for x, y in reversed(second)]             # 始点 → 変曲点
        tail = [(xe - 0.03 * k, ye) for k in range(1, 11)]   # 先まで伸ばして追従点が尽きないように
        self.i_end = len(first) + len(second) - 2
        self.i_mid = len(first) - 1
        return first + second[1:] + tail

    def _ready_now(self):
        """枠の手前で、L1 を東へ走っているか (BT が引き継ぐ条件)。"""
        if self.pose is None:
            return False
        x, y, yaw = self.pose
        dist = self._x_stop() - x
        return (self.ready_to <= dist <= self.ready_from
                and abs(wrap(yaw)) < self.ready_yaw
                and abs(y - self.lane_y) < self.ready_band)

    def publish_ready(self):
        m = Bool()
        m.data = bool(self.phase == RaceStatus.PHASE_PARKING and self.state != ST_DONE
                      and (self.engaged or self._ready_now()))
        self.pub_ready.publish(m)

    # -----------------------------------------------------------------
    def _goto(self, st):
        if st != self.state:
            self.get_logger().info(f"駐車: {ST_NAMES[self.state]} → {ST_NAMES[st]}")
        self.state = st
        self.t_state = self._now()
        s = String()
        s.data = ST_NAMES[st]
        self.pub_state.publish(s)

    def _done(self, v):
        m = Bool()
        m.data = bool(v)
        self.pub_done.publish(m)

    def _hold_or_fix(self, x, y, yaw, why):
        """枠の手前で下がれない: 止まって待つ。同じ所でくり返したら (向きが崩れていれば 1 回目から) 前へ出て向きを直す。"""
        if self._hold_xy is not None and math.hypot(x - self._hold_xy[0], y - self._hold_xy[1]) < 0.08:
            self._hold_n += 1
        else:
            self._hold_n = 1
        self._hold_xy = (x, y)
        front_ok = not (math.isfinite(self.front) and self.front < self.fix_front_min)
        if front_ok and (self._hold_n >= self.fix_after or abs(wrap(yaw)) >= self.fix_yaw):
            self.get_logger().warn(
                f"駐車: 枠の手前で下がれない ({x:.2f}, {y:.2f}, 向き {math.degrees(yaw):.0f} 度、{why}、{self._hold_n} 回目)。"
                f"前へ出て向きを直す")
            self._fix_xy = (x, y)
            self._hold_n = 0
            self._goto(ST_FIX)
        else:
            self.get_logger().warn(f"駐車: 枠の手前で{why} ({x:.2f}, {y:.2f})。止まって待つ")
            self._goto(ST_HOLD)
        return make_cmd(speed_mps=0.0, brake=True)

    def _pose_ok(self, x, y, yaw):
        """止まった姿勢で完了にしてよいか (向きが崩れていない・車体の前後が目標の枠の中・枠の手前に残っていない)。"""
        lo = self._cx() - self.slot_half + self.done_margin
        hi = self._cx() + self.slot_half - self.done_margin
        return (abs(wrap(yaw)) < self.done_yaw and x - self.body_rear >= lo and x + self.body_front <= hi
                and y <= self.end_y + self.done_dy)

    def _redo(self, x, y, yaw, why):
        """止まった姿勢がずれている: 前へ出て直して後退をやり直す。前が近い・回数を使い切ったら None (そのまま完了)。"""
        front_ok = not (math.isfinite(self.front) and self.front < self.fix_front_min)
        if self._redo_n >= self.redo_max or not front_ok:
            return None
        self._redo_n += 1
        self.get_logger().warn(
            f"駐車: {why}の姿勢がずれている ({x:.2f}, {y:.2f}, 向き {math.degrees(yaw):.0f} 度、終点 x {self._x_end():.2f})。"
            f"前へ出て直す ({self._redo_n} 回目)")
        self._fix_xy = (x, y)
        self._fix_to_x = self._x_end() if x < self._x_end() else None
        self.t_stall = None
        self._goto(ST_FIX)
        return make_cmd(speed_mps=0.0, brake=True)

    def _steer(self, kappa):
        delta = max(-self.max_steer, min(self.max_steer, math.atan(self.L * kappa)))
        return max(-1.0, min(1.0, delta * self.steer_scale))

    def on_activate(self):
        if not self.engaged:
            self.engaged = True
            self.t_engage = self._now()
            self.end_shift = 0.0
            self._t_close = None
            self._backoff_x0 = None
            self.path = self._make_path()
            self.t_stall = None
            self._hold_n = 0
            self._hold_xy = None
            self._t_front_wait = None
            self._warned_front = False
            self._redo_n = 0
            self._fix_to_x = None
            self._diag_off = False
            self._diag_hold_n = 0
            self._diag_hold_xy = None
            self._update_rear()
            self._done(False)
            self._goto(ST_LANE)
            x, y, _ = self.pose if self.pose else (float('nan'),) * 3
            self.get_logger().info(
                f"駐車開始: 目標 P{self.slot} (枠の中心 x {self._cx():.2f})、停止点 x {self._x_stop():.2f}、"
                f"いま ({x:.2f}, {y:.2f})")

    # =================================================================
    def compute(self):
        if self.state == ST_DONE:
            # 「駐車時、駆動モーターは自律停止していること」
            return make_cmd(throttle_norm=0.0, steer_norm=0.0, disarm=True)
        if self.pose is None:
            return make_cmd(speed_mps=0.0, brake=True)
        now = self._now()
        if now - self.t_engage > self.total_timeout:
            self.get_logger().warn("駐車タイムアウト。その場で停止します")
            s = String()
            s.data = 'TIMEOUT'                  # race_manager が失敗として記録する (✎ 2026-09-30)
            self.pub_state.publish(s)
            self._goto(ST_DONE)
            self._done(True)
            return make_cmd(throttle_norm=0.0, disarm=True)
        x, y, yaw = self.pose
        t = now - self.t_state

        if self.state == ST_LANE:
            rest = self._x_stop() - x
            if rest <= 0.02:
                self._goto(ST_STOP)
                return make_cmd(speed_mps=0.0, brake=True)
            rest_eff = rest - max(0.0, self.speed) * self.brake_lag
            v = min(self.v_lane, math.sqrt(max(0.0, 2.0 * self.a_dec * rest_eff)))
            v = max(v, 0.15) if rest_eff > 0.0 else 0.0
            # 前に車 (隣の枠の前で止まって後退を待つ車など) がいれば、手前で止まって待つ (✎ 2026-09-29: MPPI 2 台の
            # 3 台 attack で、P2 へ向かう黄が P1 の前で後退を待つ青を 2 s 押し続けた)
            if self._backoff_x0 is not None:
                # 下がって前の車との間を空けている途中
                clear = math.isfinite(self.rear) and self.rear < self.rear_hold
                if (not math.isfinite(self.front) or self.front >= self.front_stop
                        or self._backoff_x0 - x >= self.backoff_max or clear):
                    self._backoff_x0 = None
                    self._t_close = None
                    return make_cmd(speed_mps=0.0, brake=True)
                return make_cmd(speed_mps=-self.backoff_v, steer_norm=0.0)
            if math.isfinite(self.front):
                gap = self.front - self.front_stop
                if gap <= 0.0 and self.front >= self.front_creep_stop:
                    # 前の車を待つ。長く変わらなければ、ぶつからない近さまでゆっくり進む (待ち続けて動けなくなるのを防ぐ)
                    if self._t_front_wait is None:
                        self._t_front_wait = now
                    elif now - self._t_front_wait > self.front_wait_max:
                        if not getattr(self, '_warned_front', False):
                            self._warned_front = True
                            self.get_logger().warn(
                                f"駐車: 前 {self.front:.2f} m を {self.front_wait_max:.0f} s 待っても空かない ({x:.2f}, {y:.2f})。"
                                f"{self.front_creep_stop:.2f} m までゆっくり進む")
                        k = pursuit_curvature(x + self.ld_fwd, self.lane_y, x, y, yaw)
                        return make_cmd(speed_mps=min(v, 0.15), steer_norm=self._steer(k))
                else:
                    self._t_front_wait = None
                if gap <= 0.0:
                    too_close = self.front < self.front_stop - self.backoff_margin and abs(self.speed) < self.stop_v
                    if not too_close:
                        self._t_close = None
                    elif self._t_close is None:
                        self._t_close = now
                    elif now - self._t_close > self.backoff_wait:
                        self._backoff_x0 = x
                        self.get_logger().info(f"駐車: 前の車に近すぎる ({self.front:.2f} m)。下がって空ける")
                    return make_cmd(speed_mps=0.0, brake=True)
                v = min(v, math.sqrt(2.0 * self.a_dec * gap))
            k = pursuit_curvature(x + self.ld_fwd, self.lane_y, x, y, yaw)
            return make_cmd(speed_mps=v, steer_norm=self._steer(k))

        if self.state == ST_STOP:
            if abs(self.speed) < self.stop_v and t > 0.2:
                # 停止点を行き過ぎたら (高速で引き継ぐと 0.2 m ほど)、S 字を今の位置から始められるよう止める位置を東へずらす。
                # 行き過ぎた位置から元の S 字へ戻ると、そのぶん後ろの車の方へ下がる (✎ 2026-09-30)
                over = x - (self._x_end() + 2.0 * self.R * math.sin(self._theta()))
                if over > 0.02:
                    self.end_shift += min(over, self.max_end_shift - self.end_shift)
                    self.path = self._make_path()
                    self.get_logger().info(f"駐車: 停止点を {over:.2f} m 行き過ぎた → 止める位置を東へ {self.end_shift:.2f} m ずらす")
                self._goto(ST_PRESET)
            return make_cmd(speed_mps=0.0, brake=True)

        if self.state == ST_PRESET:
            if self._rear_approaching() and t < self.preset_t + self.hold_s:
                if not getattr(self, '_warned_rear', False):
                    self._warned_rear = True
                    self.get_logger().info(f"駐車: 後ろから車が近づいている ({self.rear:.2f} m)。後退を待つ")
                return make_cmd(speed_mps=0.0, brake=True, steer_norm=self._steer(-1.0 / self.R))
            if t > self.preset_t:
                self._warned_rear = False
                self.t_stall = None
                self._goto(ST_REVERSE)
            return make_cmd(speed_mps=0.0, brake=True, steer_norm=self._steer(-1.0 / self.R))

        if self.state == ST_REVERSE:
            reason = None
            # 枠の奥まで来ているか (後軸が終点の近く)。ここ以外で下がれない・後ろが近いのは
            # 他の車 (隣の枠へバックしてくる車など) にふさがれているので、完了にせず止まって待つ
            # (✎ 2026-09-28: 3 台の sim で、隣の車とぶつかって枠の外で「下がれない」→ 完了にしていた)
            near_end = x <= self._x_end() + 0.25 and y < self.end_y + 0.15
            blocked_rear = math.isfinite(self.rear) and self.rear < self.rear_hold
            if x <= self._x_end() and y < self.end_y + 0.15:
                reason = f"後軸が終点 x {self._x_end():.2f} に着いた"
            elif near_end and math.isfinite(self.rear_sonar) and self.rear_sonar < self.rear_stop:
                reason = f"後ろの超音波 {self.rear:.2f} m"
            elif t > self.stall_from and abs(self.speed) < self.stall_v:
                if self.t_stall is None:
                    self.t_stall = now
                elif now - self.t_stall > self.stall_t:
                    if near_end:
                        reason = "下がれない (奥の壁に着いた)"
                    else:
                        self.t_stall = None
                        return self._hold_or_fix(x, y, yaw, '下がれない')
            else:
                self.t_stall = None
            if reason is None and blocked_rear and not near_end:
                sonar_clear = not (math.isfinite(self.rear_sonar) and self.rear_sonar < self.rear_hold)
                if sonar_clear:
                    if self._diag_hold_xy is not None and math.hypot(x - self._diag_hold_xy[0], y - self._diag_hold_xy[1]) < 0.10:
                        self._diag_hold_n += 1
                    else:
                        self._diag_hold_n = 1
                    self._diag_hold_xy = (x, y)
                    if self._diag_hold_n > self.diag_hold_max:
                        self._diag_off = True
                        self._update_rear()
                        self.get_logger().warn(
                            f"駐車: 斜めの ToF だけが近いまま {self.diag_hold_max} 回待った ({x:.2f}, {y:.2f})。"
                            f"この駐車では斜めの ToF を使わずに下がる")
                        return make_cmd(speed_mps=0.0, brake=True)
                self._goto(ST_HOLD)
                self.get_logger().warn(f"駐車: 後ろに何か ({self.rear:.2f} m)。止まって待つ")
                return make_cmd(speed_mps=0.0, brake=True)
            if reason and not self._pose_ok(x, y, yaw):
                cmd = self._redo(x, y, yaw, '停止')
                if cmd is not None:
                    return cmd
            if reason:
                self.get_logger().info(
                    f"駐車: 停止 ({reason}) ({x:.2f}, {y:.2f}, 向き {math.degrees(yaw):.0f} 度)")
                self._goto(ST_SETTLE)
                return make_cmd(speed_mps=0.0, brake=True)
            # 後退の Pure Pursuit: 最寄りの点から lookahead_rev_m 先の点を狙う
            i = min(range(len(self.path)),
                    key=lambda j: (self.path[j][0] - x) ** 2 + (self.path[j][1] - y) ** 2)
            s = 0.0
            j = i
            while j + 1 < len(self.path) and s < self.ld_rev:
                s += math.hypot(self.path[j + 1][0] - self.path[j][0],
                                self.path[j + 1][1] - self.path[j][1])
                j += 1
            k = pursuit_curvature(self.path[j][0], self.path[j][1], x, y, yaw)
            if math.isfinite(self.rear) and not near_end:
                # 後ろが近いほど遅く (後ろ 0.4 m で 0.2 m/s)。HOLD が解けた直後に、後ろについていた車へ 0.5 m/s で当たった
                vmax_rear = max(0.10, 0.8 * (self.rear - self.rear_hold))
            else:
                vmax_rear = self.v_rev
            rem = sum(math.hypot(self.path[m + 1][0] - self.path[m][0],
                                 self.path[m + 1][1] - self.path[m][1])
                      for m in range(i, self.i_end))
            v = max(self.v_rev_min, min(self.v_rev, math.sqrt(2.0 * self.a_rev * max(0.0, rem))))
            v = min(v, vmax_rear)
            if i >= self.i_mid:
                v = min(v, self.v_rev2)
            return make_cmd(speed_mps=-v, steer_norm=self._steer(k))

        if self.state == ST_FIX:
            # 前へ出ながら向きを東 (0) へ戻す。戻った・出きった・前が近い・L1 に出そう・時間切れで後退をやり直す
            moved = math.hypot(x - self._fix_xy[0], y - self._fix_xy[1])
            straight = abs(wrap(yaw)) < 0.06 and (self._fix_to_x is None or x >= self._fix_to_x)
            if (straight or moved >= self.fix_max or t > 3.0 or y > self.lane_y - 0.35
                    or (math.isfinite(self.front) and self.front < self.fix_front_min)):
                self.t_stall = None
                self._fix_to_x = None
                self._goto(ST_REVERSE)
                return make_cmd(speed_mps=0.0, brake=True)
            if self._fix_to_x is not None and abs(wrap(yaw)) < 0.06:
                k = pursuit_curvature(x + self.ld_fwd, self.end_y, x, y, yaw)   # 向きは良い: 終点まで真っすぐ前へ
            else:
                k = -math.copysign(1.0 / self.R, wrap(yaw))
            return make_cmd(speed_mps=self.fix_v, steer_norm=self._steer(k))

        if self.state == ST_HOLD:
            # 後ろが空いたら (または hold_s 待ったら) 後退を続ける
            clear = not (math.isfinite(self.rear) and self.rear < self.rear_hold)
            if (clear and t > 0.5) or t > self.hold_s:
                self.t_stall = None
                self._goto(ST_REVERSE)
            return make_cmd(speed_mps=0.0, brake=True)

        if self.state == ST_SETTLE:
            if t > self.settle_t and abs(self.speed) < self.stop_v:
                # 自己位置が疑わしい間 (と解けて 0.5 s) は完了にしない。解けると位置が飛ぶことがある (valP 015: 1.3 m)
                if (self.loc_doubt or now - self._t_doubt_end < 0.5) and t < self.settle_t + self.settle_doubt_max:
                    return make_cmd(speed_mps=0.0, brake=True)
                if not self._pose_ok(x, y, yaw):
                    cmd = self._redo(x, y, yaw, '止まったあと')
                    if cmd is not None:
                        return cmd
                self.get_logger().info(
                    f"駐車完了: P{self.slot} ({x:.2f}, {y:.2f}, 向き {math.degrees(yaw):.0f} 度)、"
                    f"引き継いでから {now - self.t_engage:.1f} s")
                self._goto(ST_DONE)
                self._done(True)
                return make_cmd(throttle_norm=0.0, disarm=True)
            return make_cmd(speed_mps=0.0, brake=True)

        return make_cmd(speed_mps=0.0, brake=True)


main = spin_controller(ParkingController)

if __name__ == '__main__':
    main()
