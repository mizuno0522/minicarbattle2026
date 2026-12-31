#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
スタック自動脱出コントローラ。

★既定の脱出 (recovery_style: back_then_mppi、2026-09-28 ユーザー方針):
  ルールベースでまっすぐ下がり、前進の立て直しは MPPI に任せる
  (自動運転AIチャレンジのリカバリーと同じ分担: 後退 → 通常の追従器で前進)。
  PRESET: 舵を中立に戻す (動かない)
  BACK  : 舵 0 で back_speed_mps で後退。straight_back_distance_m 下がる・
          後方が塞がる (後方超音波)・straight_back_max_s のどれかで終わり
  → 完了を通知し、BT が MPPI へ戻す。MPPI は弧長刻みなので低速でも舵が出る。
  舵を切ったまま下がって回頭する従来の手順は recovery_style: legacy で残す (下の説明)。

レギュレーション上、手動復帰は
  予選 +5s/回、決勝 △0.5周/回
のペナルティになり、「自動復帰できるマシンを優遇」と明記されている。
また「3秒以上のスタック / 走行不能」は救済(=審判が回収)の対象なので、
3 秒に達する前に自力で抜けきる必要がある。

脱出シーケンス:
  PRESET: 舵を先に切り切る (アクチュエータ遅れの吸収。ここでは動かない)
  BACK  : 壁側へ舵を切ったまま後退し、ノーズを壁から引き剥がす
  TURN  : 空いている側へ舵を切って前進
  VERIFY: 前方が開けていて実際に進んでいるか確認
  失敗したら PRESET へ戻り、逆方向で再試行する (最大 max_attempts 回)

後退の切り上げ条件 (時間だけに頼らない):
  ① 前方が clear_distance_m 以上空いた
  ② 進入時からのヨー変化が target_yaw_change_rad 以上になった
  ③ 幾何学的な最小後退量 S_min に達した
     S_min ≒ R_min * asin(車幅 / R_min),  R_min = ホイールベース / tan(最大舵角)
     「壁からノーズを外すのに物理的に必要な最小距離」。これに達した瞬間に
     前進へ移ることで、無駄な後退時間を削る。
  ④ 後方が塞がった (LiDAR がある場合のみ判定)
  いずれも満たさなくても back_time_s で打ち切る (安全側)。

逆走に注意する:
  「マシンが逆走した時」も救済対象なので、脱出中に 180 度回ってしまうと
  意味がない。スタック検出時のヨー角を基準に、復帰後の向きが基準から
  ±max_heading_deviation 以内に収まる回頭方向を優先して選ぶ。
"""

import math

import numpy as np
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Bool, Float32, String
from sensor_msgs.msg import Range
from nav_msgs.msg import Odometry

from minicar_msgs.msg import LaneInfo, ZoneState

from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_RECOVERY)


ST_PRESET = 4
ST_BACK = 0
ST_TURN = 1
ST_VERIFY = 2
ST_DONE = 3

ST_NAMES = {ST_PRESET: 'PRESET', ST_BACK: 'BACK', ST_TURN: 'TURN',
            ST_VERIFY: 'VERIFY', ST_DONE: 'DONE'}


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class RecoveryController(ControllerBase):

    def __init__(self):
        super().__init__('recovery_controller', 'recovery',
                         PRIORITY_RECOVERY, rate_hz=30.0)
        self.required_inputs = {'/odom'}  # 選ばれてからそろうまで待つ入力 (controller_base)

        self.declare_parameter('back_time_s', 0.55)
        self.declare_parameter('turn_time_s', 0.70)
        self.declare_parameter('verify_time_s', 0.40)
        self.declare_parameter('back_speed_mps', -0.45)
        self.declare_parameter('turn_speed_mps', 0.55)
        self.declare_parameter('steer_amplitude', 0.85)
        self.declare_parameter('max_attempts', 4)
        self.declare_parameter('clear_distance_m', 0.45)
        self.declare_parameter('progress_speed_mps', 0.15)
        self.declare_parameter('max_heading_deviation_rad', 1.4)   # 約80度
        self.declare_parameter('total_timeout_s', 6.0)
        # トンネル等でカメラ(lane)が使えない場面の脱出成功判定に使う、
        # 「どちらの壁にも張り付いていない」とみなす左右 ToF の最小クリアランス。
        self.declare_parameter('tunnel_side_clear_m', 0.10)
        # --- 後退の切り上げ (幾何 + ヨー変化) ---
        # 狭所 (⑤狭い道) での脱出: 左右 ToF の和 (= 通路幅) が narrow_width_m 未満なら
        # 舵と回頭量を絞る。幅 0.65 m のレーンで 35 度回頭すると前端が約 0.17 m
        # 横へ振れ、反対側の仕切りに寄る (sim: 車体外周 0.045 m)。0 で無効。
        # 脱出が短時間に起動し直された時 (スタック検出が出入りする) は、最初の向きと
        # 逃げる方向を保持する。取り直すと、車が動き始めた後の傾いた姿勢を「元の向き」と
        # して覚えたり、方向が左右に反転して両側へ振ったりする (sim 2026-09-19)。
        self.declare_parameter('reactivate_hold_s', 2.0)
        self.declare_parameter('narrow_width_m', 0.0)
        self.declare_parameter('narrow_steer_amplitude', 0.35)
        self.declare_parameter('narrow_yaw_change_rad', 0.20)
        self.declare_parameter('steer_preset_s', 0.15)      # 舵を切り切る待ち
        self.declare_parameter('target_yaw_change_rad', 0.61)   # 約35度
        self.declare_parameter('wheelbase_m', 0.210)   # M-05
        self.declare_parameter('max_steer_rad', 0.42)
        self.declare_parameter('vehicle_width_m', 0.22)
        self.declare_parameter('rear_clear_m', 0.12)        # 後方の最低余裕
        # 後方45度 ToF を廃止したぶんの補正。後退は常に舵を切ったまま行うので
        # 車体後端の**角**が真後ろより先に壁へ当たる。斜めを見るセンサが無く
        # なった今、超音波 1 本の値からこの分を引いて安全側に倒す。
        self.declare_parameter('rear_corner_margin_m', 0.05)
        # 後方を見るのは超音波 1 本だけ。LiDAR は前方マウントで後ろ 90 度が
        # 死角になるため、/scan は当てにしない。
        self.declare_parameter('use_rear_sensors', True)
        self.declare_parameter('use_scan_rear', False)      # LiDAR で後方を見る
        # --- まっすぐ下がって MPPI に渡す (既定) ---
        self.declare_parameter('recovery_style', 'back_then_mppi')   # back_then_mppi / legacy
        self.declare_parameter('straight_back_distance_m', 0.40)
        self.declare_parameter('straight_back_max_s', 1.5)
        # --- 自動運転AIチャレンジ 2026 の脱出の仕様 (実機決勝 F1、縮尺 約 0.2 倍) ---
        # 既定は 0 (無効 = 上の単純な後退)。docs/minicar2026_design_record.html #62
        # ① 短い間隔で繰り返したら後退を延ばす: 距離 × (1 + escalate × 連続回数)、上限 max_m。
        #    連続回数は前回の終わりから streak_reset_s 以内に始まったら 1 増える
        #    (AIチャレンジ: 3.0 m × (1+0.6·streak)、上限 5.0 m、20 s)
        self.declare_parameter('back_escalate', 0.0)
        self.declare_parameter('back_escalate_max_m', 1.0)
        self.declare_parameter('back_streak_reset_s', 20.0)
        # ② 後退中に、ルートの向きへ戻す小さな舵 [rad] (AIチャレンジ: ±0.15 rad、ゲイン 1.0)。
        #    連続回数 back_steer_zero_streak 以上 (深い楔) では 0 (まっすぐ) に戻す
        #    (AIチャレンジ: 深い楔で舵 0 にして連鎖の最大 87 → 1)
        self.declare_parameter('back_heading_steer_rad', 0.0)
        self.declare_parameter('back_steer_zero_streak', 2)
        # ③ N1 (後方の確認) を後方超音波で: 始める時点で後ろの空きが rear_clear_m + back_rear_skip_m
        #    未満なら下がらずに MPPI へ渡す (AIチャレンジ: 空きが 0.3 m 未満なら前進から始める。
        #    止めて固まるとそれ自体が楔になる)。0 で無効
        self.declare_parameter('back_rear_skip_m', 0.0)
        # 後ろの車に合わせて後退を加減する (N2、✎ 2026-10-01: 3 台戦の強い追突の多くが脱出の後退中で、後ろの超音波
        # 0.12 m まで止まらず、後ろにいた車・近づいてくる車に当たった)
        self.declare_parameter('back_wait_approach_s', 1.0)   # 始める前に後ろから近づいている間は最長これだけ待つ
        self.declare_parameter('back_slow_range_m', 0.35)     # 後ろの空き (rear_clear 超え) がこれ未満なら遅く下がる
        self.declare_parameter('back_slow_min_frac', 0.35)
        self.declare_parameter('back_abort_closing_mps', 0.3) # 後ろとの距離が自分の後退より速く縮んだらやめる
        # 斜め後ろの片側が近いときは、反対側へ舵を切って後ろを逃がす (✎ 2026-10-01: 後ろが塞がると後退をやめるだけでは下がりきれず、
        # ⑤の入り直しが増えた)。近さ diag_steer_on_m で切り始め、diag_steer_full_m で diag_steer_max (全舵比)
        self.declare_parameter('diag_steer_on_m', 0.6)
        self.declare_parameter('diag_steer_full_m', 0.3)
        self.declare_parameter('diag_steer_max', 0.8)
        # 同じ所で脱出がこれだけ続いたら斜めの ToF を使わない (挟まれたときは、ゆっくり下がって軽く押しのけてでも抜ける)。
        # 前をふさがれ斜め後ろにも車がいる場面で、当たらないように下がるだけでは入り直しに失敗し続け、自動復帰 12〜31 回 (✎ 2026-10-01)
        self.declare_parameter('diag_off_streak', 2)
        # ④ 後退中のストール見張り: 後退を始めて 0.3 s 後から、|v| < 0.05 m/s がこの秒数続いたら
        #    後退を打ち切って MPPI へ (壁や車に押し付けたまま駆動しない。モーター保護)。0 で無効
        self.declare_parameter('back_stall_s', 0.0)
        #    実機の Nano は後退の前に 1.2 秒ブレーキを掛けるので、実機の設定では動き出すまで待ってから見張る
        self.declare_parameter('back_stall_from_s', 0.3)
        # ⑤ 下がった距離を /odom と /fusion/odom の速さの大きい方で数える (✎ 2026-10-29 実機)。回転センサの無い実機の
        #    /odom はスロットルからの見積もりで、後退は実際の 1/2〜1/3 (-0.25 に対し実 -0.8 m/s、LiDAR の正面距離で確認) と
        #    出て、0.6〜1.0 m の目標で 1.2〜2.4 m 下がっていた
        self.declare_parameter('back_count_fusion', False)
        # ⑥ 短い間隔で続いた脱出 (連続回数が続く間) で下がる距離の合計の上限 [m]。超えたら下がらずに MPPI へ。0 で無効。
        #    後ろを見るセンサが無いと後退は見えない方向へ動くだけになる (✎ 2026-10-29 実機: 後方超音波が出ておらず、
        #    4 回続いた脱出で合計 約 7 m 下がり、反対側の壁に当たった)。狭い道の入り直し (BT からの距離の指定) は対象外
        self.declare_parameter('back_streak_total_max_m', 0.0)
        # ⑦ 下がった距離を LiDAR (前方 ±45 度) の距離の伸びでも数え、見積もりと大きい方を使う (✎ 2026-10-29 実機)。
        #    ⑤ の融合の速さもスロットルからの見積もりで、後退は実 -1.2〜-1.8 m/s を -0.0〜-0.5 と出していた。速度の PI が
        #    遅いと見てスロットルを -0.42 まで上げ、0.6 m の目標で 2.4 m 下がって後ろの壁に当たった。前方の壁は後退中も見えている
        self.declare_parameter('back_count_lidar', False)

        p = self.get_parameter
        self.back_time = float(p('back_time_s').value)
        self.turn_time = float(p('turn_time_s').value)
        self.verify_time = float(p('verify_time_s').value)
        self.back_speed = float(p('back_speed_mps').value)
        self.turn_speed = float(p('turn_speed_mps').value)
        self.steer_amp = float(p('steer_amplitude').value)
        self.max_attempts = int(p('max_attempts').value)
        self.clear_dist = float(p('clear_distance_m').value)
        self.progress_speed = float(p('progress_speed_mps').value)
        self.max_dev = float(p('max_heading_deviation_rad').value)
        self.total_timeout = float(p('total_timeout_s').value)
        self.side_clear = float(p('tunnel_side_clear_m').value)
        self.preset_time = float(p('steer_preset_s').value)
        self.target_dyaw = float(p('target_yaw_change_rad').value)
        self._steer_amp_cfg = float(p('steer_amplitude').value)
        self._target_dyaw_cfg = self.target_dyaw
        self.narrow_width = float(p('narrow_width_m').value)
        self.narrow_steer_amp = float(p('narrow_steer_amplitude').value)
        self.narrow_dyaw = float(p('narrow_yaw_change_rad').value)
        self.narrow = False
        self.reactivate_hold = float(p('reactivate_hold_s').value)
        self.style = str(p('recovery_style').value)
        self.sb_dist = float(p('straight_back_distance_m').value)
        self.sb_max = float(p('straight_back_max_s').value)
        self.esc_k = float(p('back_escalate').value)
        self.esc_max = float(p('back_escalate_max_m').value)
        self.streak_reset = float(p('back_streak_reset_s').value)
        self.back_steer_rad = float(p('back_heading_steer_rad').value)
        self.steer_zero_streak = int(p('back_steer_zero_streak').value)
        self.rear_skip = float(p('back_rear_skip_m').value)
        self.back_wait_appr = float(p('back_wait_approach_s').value)
        self.back_slow_range = float(p('back_slow_range_m').value)
        self.back_slow_min = float(p('back_slow_min_frac').value)
        self.back_abort_closing = float(p('back_abort_closing_mps').value)
        self.diag_on = float(p('diag_steer_on_m').value)
        self.diag_full = float(p('diag_steer_full_m').value)
        self.diag_max = float(p('diag_steer_max').value)
        self.diag_off_streak = int(p('diag_off_streak').value)
        self._diag_logged = False
        self._rear_hist = []
        self.rear_diag = [float('inf'), float('inf')]
        self.declare_parameter('rear_diag_angle_deg', 35.0)
        self._diag_ang = math.radians(float(p('rear_diag_angle_deg').value))
        self.back_stall = float(p('back_stall_s').value)
        self.back_stall_from = float(p('back_stall_from_s').value)
        self.back_count_fusion = bool(p('back_count_fusion').value)
        self.back_count_lidar = bool(p('back_count_lidar').value)
        self._scan_fwd = None             # (時刻, 前方 ±45 度の距離, cos)
        self._scan0 = None                # 後退を始めたときの前方の距離
        self.streak_total_max = float(p('back_streak_total_max_m').value)
        self._streak_back = 0.0           # 連続回数が続く間に下がった距離の合計
        self.fusion_speed = None
        self._fusion_t = None
        self.max_steer_rad = float(p('max_steer_rad').value)
        self.streak = 0
        self._last_done_t = None
        self._still_since = None
        self.sb_target = self.sb_dist
        self.ref = None
        self._last_active_t = None
        wb = float(p('wheelbase_m').value)
        steer_max = float(p('max_steer_rad').value)
        width = float(p('vehicle_width_m').value)
        r_min = wb / max(1e-3, math.tan(steer_max))
        self.s_min = r_min * math.asin(min(1.0, width / r_min))
        self.rear_clear = float(p('rear_clear_m').value)
        self.rear_corner_margin = float(p('rear_corner_margin_m').value)
        self.use_scan_rear = bool(p('use_scan_rear').value)
        self.use_rear_sensors = bool(p('use_rear_sensors').value)
        self.rear_dist = float('inf')       # /scan から (使う場合)
        self.rear_sonar = float('inf')      # 真後ろの超音波
        self.back_yaw0 = 0.0
        self.back_dist = 0.0
        self._last_back_t = None

        # --- 入力 ---
        self.front = float('inf')
        self.tof_l = float('inf')
        self.tof_r = float('inf')
        self.speed = 0.0
        self.yaw = 0.0
        self.lane = None
        self.zone = None

        # --- 状態 ---
        self.state = ST_BACK
        self.state_start = None
        self.attempt = 0
        self.escape_dir = 1        # +1: 左へ回頭 / -1: 右へ回頭
        self.entry_yaw = 0.0
        self.entry_time = None

        # センサ (ToF / 超音波) は実機ドライバに合わせ BEST_EFFORT で購読する
        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_input(Range, '/sensors/sonar_front', self.cb_front, sensor_qos)
        self.create_input(Range, '/sensors/tof_left', self.cb_left, sensor_qos)
        self.create_input(Range, '/sensors/tof_right', self.cb_right, sensor_qos)
        if bool(p('use_rear_sensors').value):
            self.create_input(Range, '/sensors/sonar_rear',
                                     self.cb_rear_sonar, sensor_qos)
            # 後ろの左右の斜めの ToF (あれば。✎ 2026-10-01): 近づいてくる車の判定と、後退の通り道にあるものの距離に使う
            self.create_input(Range, '/sensors/tof_rl', lambda m: self._cb_diag(0, m), sensor_qos)
            self.create_input(Range, '/sensors/tof_rr', lambda m: self._cb_diag(1, m), sensor_qos)
        self.create_input(Odometry, '/odom', self.cb_odom, 10)
        if self.back_count_fusion:
            self.create_input(Odometry, '/fusion/odom', self.cb_fusion_odom, 10)
        # 次の脱出で下がる距離の指定 (BT。狭い道で前の車が止まったまま動かず、もう一方の車線へ入り直すとき)。
        # 選ばれる前に届くので、選ばれている間だけの購読 (create_input) にはしない
        self._back_req = None             # (距離 m, 受信時刻)
        self.create_subscription(Float32, '/behavior/recovery_back_m',
                                 lambda m: setattr(self, '_back_req', (float(m.data), self.get_clock().now().nanoseconds * 1e-9)), 10)
        from nav_msgs.msg import Path
        self.create_input(Path, '/route/reference',
                                 lambda m: setattr(self, 'ref', [(q.pose.position.x, q.pose.position.y) for q in m.poses]), 1)
        self.create_input(LaneInfo, '/lane_info', self.cb_lane, 10)
        self.create_input(ZoneState, '/zone_state', self.cb_zone, 10)
        if self.back_count_lidar:
            from sensor_msgs.msg import LaserScan
            self.create_input(LaserScan, '/scan', self.cb_scan_fwd,
                              QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                         history=QoSHistoryPolicy.KEEP_LAST, depth=1))
        if bool(p('use_scan_rear').value):
            from sensor_msgs.msg import LaserScan
            sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                    history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.create_input(LaserScan, '/scan', self.cb_scan, sensor_qos)

        self.pub_done = self.create_publisher(Bool, '/behavior/recovery_done', 10)
        self.pub_state = self.create_publisher(String, '/behavior/recovery_state', 10)

    # -----------------------------------------------------------------
    def cb_front(self, msg: Range):
        self.front = msg.range

    def cb_left(self, msg: Range):
        self.tof_l = msg.range

    def cb_right(self, msg: Range):
        self.tof_r = msg.range

    def _cb_diag(self, i, msg):
        self.rear_diag[i] = msg.range

    def _diag(self):
        """斜めの ToF の値 (同じ所で脱出が diag_off_streak 回続いたら使わない)。"""
        if self.streak >= self.diag_off_streak:
            return [float('inf'), float('inf')]
        return self.rear_diag

    def _rear_min(self):
        """後ろの 3 つ (真後ろの超音波・斜めの ToF 2 つ) の近い方 (近づいてくる車の判定用)。"""
        return min([self.rear_sonar] + self._diag())

    def _rear_path(self):
        """まっすぐ下がる通り道にあるものまでの距離: 超音波と、斜めの ToF のうち通り道 (横 0.16 m 以内) に入るもの。"""
        c = [self.rear_sonar]
        for r in self._diag():
            if math.isfinite(r) and r * math.sin(self._diag_ang) < 0.16:
                c.append(r * math.cos(self._diag_ang))
        return min(c)

    def cb_rear_sonar(self, msg: Range):
        self.rear_sonar = msg.range
        now = self.get_clock().now().nanoseconds * 1e-9
        self._rear_hist.append((now, self._rear_min()))
        while self._rear_hist and now - self._rear_hist[0][0] > 0.6:
            self._rear_hist.pop(0)

    def _rear_closing(self):
        """後ろとの距離が縮む速さ [m/s] (直近 0.4 s)。測れなければ 0。"""
        h = [(t, r) for t, r in self._rear_hist if math.isfinite(r)]
        if len(h) < 2:
            return 0.0
        t1, r1 = h[-1]
        old = [(t, r) for t, r in h if t1 - t >= 0.3]
        if not old:
            return 0.0
        t0, r0 = old[-1]
        return (r0 - r1) / max(1e-3, t1 - t0)

    def rear_clearance(self):
        """
        後退できる距離。後方超音波 (真後ろ 1 本) から求める。

        後方45度 ToF を廃止したので、斜め後ろは誰も見ていない。後退は常に
        舵を切ったまま行い、車体後端の角が真後ろより先に壁へ届くため、
        超音波の値から `rear_corner_margin_m` を引いて安全側に評価する。
        (45度 ToF があった頃は d*cos45 でこの角を直接見ていた)
        """
        cands = []
        if self.use_rear_sensors and math.isfinite(self.rear_sonar):
            cands.append(max(0.0, self.rear_sonar - self.rear_corner_margin))
        if self.use_scan_rear and math.isfinite(self.rear_dist):
            cands.append(self.rear_dist)
        return min(cands) if cands else float('inf')

    def cb_odom(self, msg: Odometry):
        self.speed = msg.twist.twist.linear.x
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def cb_fusion_odom(self, msg: Odometry):
        self.fusion_speed = msg.twist.twist.linear.x
        self._fusion_t = self.get_clock().now().nanoseconds * 1e-9

    def cb_scan_fwd(self, msg):
        """前方 ±45 度の距離を取っておく (⑦ back_count_lidar)。"""
        r = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + np.arange(r.size) * msg.angle_increment
        k = np.abs(ang) < math.radians(45.0)
        self._scan_fwd = (self.get_clock().now().nanoseconds * 1e-9, r[k].copy(), np.cos(ang[k]).astype(np.float32))

    def _lidar_backed(self, now):
        """後退を始めてから前方の距離が伸びたぶん [m] (まっすぐ下がると角度 a の点は d cos a 伸びる)。使えなければ None。"""
        if self._scan0 is None or self._scan_fwd is None or now - self._scan_fwd[0] > 0.3:
            return None
        r0, (_, r1, c) = self._scan0, self._scan_fwd
        if r0.size != r1.size:
            return None
        with np.errstate(invalid='ignore'):
            ok = np.isfinite(r0) & np.isfinite(r1) & (r0 > 0.05) & (r1 > 0.05) & (r0 < 5.0) & (r1 < 5.0)
            if np.count_nonzero(ok) < 20:
                return None
            return max(0.0, float(np.median((r1[ok] - r0[ok]) / c[ok])))

    def _back_speed_now(self):
        """後ろ向きの速さ [m/s] (下がった距離を数える用。パラメータ back_count_fusion の説明)。"""
        v = max(0.0, -self.speed)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.fusion_speed is not None and self._fusion_t is not None and now - self._fusion_t < 0.3:
            v = max(v, -self.fusion_speed)
        return v

    def cb_lane(self, msg: LaneInfo):
        self.lane = msg

    def cb_scan(self, msg):
        """後方セクタ (|角度| > 120度) の最短距離。後退の安全確認に使う。"""
        import numpy as np
        r = np.asarray(msg.ranges, dtype=float)
        if r.size == 0:
            return
        ang = msg.angle_min + np.arange(r.size) * msg.angle_increment
        m = (np.abs(ang) > 2.09) & np.isfinite(r) & (r > msg.range_min)
        self.rear_dist = float(np.min(r[m])) if np.any(m) else float('inf')

    def cb_zone(self, msg: ZoneState):
        self.zone = msg

    # -----------------------------------------------------------------
    def on_activate(self):
        self.state = ST_PRESET
        self.state_start = self.get_clock().now()
        self.entry_time = self.state_start
        if self.style == 'back_then_mppi':
            self.back_dist = 0.0
            self._scan0 = None
            self._last_back_t = None
            self._still_since = None
            now_s = self.state_start.nanoseconds * 1e-9
            if self._last_done_t is not None and now_s - self._last_done_t < self.streak_reset:
                self.streak += 1
            else:
                self.streak = 0
                self._streak_back = 0.0
            self.sb_target = min(self.sb_dist * (1.0 + self.esc_k * self.streak),
                                 max(self.sb_dist, self.esc_max))
            requested = self._back_req is not None and now_s - self._back_req[1] < 2.0
            if requested:
                self.sb_target = max(self.sb_dist, self._back_req[0])
                self.get_logger().warn(f"下がる距離の指定: {self.sb_target:.2f} m (狭い道の入り直し)")
            self._back_req = None
            if self.streak_total_max > 0.0 and not requested:
                self.sb_target = min(self.sb_target, self.streak_total_max - self._streak_back)
            self._diag_logged = False
            self._publish_done(False)
            self.get_logger().warn(
                f"スタック脱出開始: 後退 {self.sb_target:.2f} m (連続 {self.streak}) → MPPI で前進")
            if (self.rear_skip > 0.0 and self.use_rear_sensors and math.isfinite(self.rear_sonar)
                    and self.rear_sonar < self.rear_clear + self.rear_skip):
                self.get_logger().info(f"後ろの空き {self.rear_sonar:.2f} m: 下がらずに MPPI へ")
                self._goto(ST_DONE)
                self._publish_done(True)
            elif self.sb_target < 0.10:
                self.get_logger().warn(
                    f"続いた脱出で合計 {self._streak_back:.2f} m 下がった (上限 {self.streak_total_max:.2f} m): 下がらずに MPPI へ")
                self._goto(ST_DONE)
                self._publish_done(True)
            return
        now_s = self.state_start.nanoseconds * 1e-9
        resumed = (self._last_active_t is not None
                   and now_s - self._last_active_t < self.reactivate_hold)
        self.attempt = 0
        if not resumed:
            self.entry_yaw = self.yaw
            self.escape_dir = self._choose_direction()
        narrow = (self.narrow_width > 0.0
                  and math.isfinite(self.tof_l) and math.isfinite(self.tof_r)
                  and self.tof_l + self.tof_r < self.narrow_width)
        self.narrow = narrow
        self.steer_amp = self.narrow_steer_amp if narrow else self._steer_amp_cfg
        self.target_dyaw = self.narrow_dyaw if narrow else self._target_dyaw_cfg
        if narrow:
            self.get_logger().warn(
                f"狭所 (幅 {self.tof_l + self.tof_r:.2f} m): 舵 {self.steer_amp} / 回頭 {self.target_dyaw} rad に絞る")
        self._publish_done(False)
        self.get_logger().warn(
            f"スタック脱出開始 (逃げる方向={'左' if self.escape_dir > 0 else '右'})"
        )

    def on_deactivate(self):
        self._last_active_t = self.get_clock().now().nanoseconds * 1e-9
        if self.style == 'back_then_mppi':
            self._streak_back += self.back_dist
        self._last_done_t = self._last_active_t
        self._publish_done(False)

    # -----------------------------------------------------------------
    def _choose_direction(self):
        """
        空いている側を優先しつつ、脱出後の向きが元の進行方向から
        大きく外れない側を選ぶ (逆走による救済を避けるため)。
        """
        left = self.tof_l if math.isfinite(self.tof_l) else 2.0
        right = self.tof_r if math.isfinite(self.tof_r) else 2.0

        # コリドー情報があればそちらを優先 (壁の向こう側は見えていない)
        if self.lane is not None and self.lane.valid:
            left = max(left, self.lane.left_margin_m)
            right = max(right, self.lane.right_margin_m)

        base = 1 if left > right else -1

        # 既に元の向きから外れているなら、戻す側へ回頭する
        dev = wrap_pi(self.yaw - self.entry_yaw)
        if abs(dev) > self.max_dev:
            return -1 if dev > 0 else 1
        return base

    def _in_tunnel(self):
        return self.zone is not None and self.zone.zone == ZoneState.ZONE_TUNNEL

    def _lane_usable(self):
        """コリドー(カメラ)復帰を脱出判定に使える状況か。
        トンネル内は lane.valid=False が常態なので使わない。"""
        return self.lane is not None and not self._in_tunnel()

    def _sides_clear(self):
        """左右 ToF が両側とも一定以上=どちらの壁にも張り付いていない状態。
        カメラが使えないトンネル内の脱出成功判定に使う。"""
        l, r = self.tof_l, self.tof_r
        if not (math.isfinite(l) and math.isfinite(r)):
            return False
        return min(l, r) > self.side_clear

    def _elapsed(self):
        if self.state_start is None:
            return 0.0
        return (self.get_clock().now() - self.state_start).nanoseconds * 1e-9

    def _goto(self, state):
        self.state = state
        self.state_start = self.get_clock().now()
        s = String()
        s.data = ST_NAMES[state]
        self.pub_state.publish(s)

    def _publish_done(self, value):
        m = Bool()
        m.data = bool(value)
        self.pub_done.publish(m)

    # =================================================================
    def _compute_straight(self, t):
        """まっすぐ下がって、終わったら完了を通知する (前進は MPPI)。"""
        if self.state == ST_PRESET:
            approaching = (self.use_rear_sensors and math.isfinite(self._rear_min()) and self._rear_min() < 1.0
                           and self._rear_closing() > 0.2)
            if t > self.preset_time and not (approaching and t < self.preset_time + self.back_wait_appr):
                self._goto(ST_BACK)
            return make_cmd(speed_mps=0.0, steer_norm=0.0, brake=True)
        if self.state == ST_BACK:
            now = self.get_clock().now().nanoseconds * 1e-9
            if self._last_back_t is not None:
                # 後ろ向きに動いたぶんだけ数える。abs() だと、壁に押し付けた直後で速度の推定がまだ前向きに
                # 残っている間も「下がった」と数え、実際は動かないまま後退を終えていた (2026-10-13 sim)
                self.back_dist += self._back_speed_now() * (now - self._last_back_t)
            self._last_back_t = now
            if self.back_count_lidar:
                if self._scan0 is None and self._scan_fwd is not None and now - self._scan_fwd[0] < 0.3:
                    self._scan0 = self._scan_fwd[1]
                d_lidar = self._lidar_backed(now)
                if d_lidar is not None and d_lidar > self.back_dist:
                    self.back_dist = d_lidar
            rear = self._rear_path() if self.use_rear_sensors else float('inf')
            rear_blocked = rear < self.rear_clear
            # 後ろとの距離が、自分の後退の速さより back_abort_closing 以上速く縮む = 後ろから車が近づいてくる → やめる
            if t > 0.3 and self._rear_closing() > abs(self.speed) + self.back_abort_closing and rear < 1.0:
                rear_blocked = True
            t_max = max(self.sb_max, self.sb_target / max(0.1, abs(self.back_speed)) + 0.4)
            stalled = False
            if self.back_stall > 0.0 and t > self.back_stall_from:
                if abs(self.speed) < 0.05:
                    self._still_since = self._still_since or now
                    stalled = now - self._still_since >= self.back_stall
                else:
                    self._still_since = None
            if self.back_dist >= self.sb_target or rear_blocked or t > t_max or stalled:
                why = ('後方が塞がっている' if rear_blocked else
                       f'{self.back_dist:.2f} m 下がった' if self.back_dist >= self.sb_target else
                       '動けない (ストール)' if stalled else '時間切れ')
                self.get_logger().info(f"後退を終了 ({why}、{t:.1f} s) → MPPI へ")
                self._goto(ST_DONE)
                self._publish_done(True)
                return make_cmd(speed_mps=0.0, steer_norm=0.0, brake=True)
            frac = 1.0
            if math.isfinite(rear):
                frac = max(self.back_slow_min, min(1.0, (rear - self.rear_clear) / self.back_slow_range))
            # 斜め後ろの近い側から後ろを逃がす: 後退で左に切ると後ろは左へ振れる。右後ろが近ければ左 (+)、左後ろが近ければ右 (−)
            near = lambda r: (0.0 if not math.isfinite(r) else
                              max(0.0, min(1.0, (self.diag_on - r) / max(1e-3, self.diag_on - self.diag_full))))
            dg = self._diag()
            dodge = (near(dg[1]) - near(dg[0])) * self.diag_max
            if abs(dodge) > 0.05 and not self._diag_logged:
                self._diag_logged = True
                self.get_logger().info(f"斜め後ろが近い (左 {self.rear_diag[0]:.2f} / 右 {self.rear_diag[1]:.2f} m) → "
                                       f"{'左' if dodge > 0 else '右'}へ切って下がる")
            steer = max(-1.0, min(1.0, self._back_steer() + dodge))
            return make_cmd(speed_mps=self.back_speed * frac, steer_norm=steer)
        return make_cmd(speed_mps=0.0, steer_norm=0.0, brake=True)

    def _back_steer(self):
        """
        後退中の舵 (②)。ルートの参照 (車体座標) の 0.6 m 先の方向 e (左が正) へ車体を
        回す: 後退で舵 δ を切ると車体は -δ の向きに回るので δ = -e (±上限)。
        """
        if self.back_steer_rad <= 0.0 or self.streak >= self.steer_zero_streak or not self.ref:
            return 0.0
        s, (px, py) = 0.0, self.ref[0]
        for x, y in self.ref[1:]:
            s += math.hypot(x - px, y - py)
            px, py = x, y
            if s >= 0.6:
                break
        e = math.atan2(py, px)
        d = max(-self.back_steer_rad, min(self.back_steer_rad, -e))
        return d / max(1e-3, self.max_steer_rad)

    def compute(self):
        t = self._elapsed()
        if self.style == 'back_then_mppi':
            return self._compute_straight(t)

        # 全体タイムアウト: これ以上続けても抜けられないので通常走行へ戻す
        if self.entry_time is not None:
            total = (self.get_clock().now() - self.entry_time).nanoseconds * 1e-9
            if total > self.total_timeout:
                self.get_logger().error(
                    "脱出タイムアウト。通常走行に戻して復帰を試みます。")
                self._publish_done(True)
                return make_cmd(speed_mps=self.progress_speed, steer_norm=0.0)

        # --- PRESET: 動かずに舵だけ切り切る ---
        # 舵が真っ直ぐのまま後退を始めると、直進バックのぶんだけ時間と
        # 距離を無駄にし、壁への再接触リスクも上がる。
        if self.state == ST_PRESET:
            if t > self.preset_time:
                self.back_yaw0 = self.yaw
                self.back_dist = 0.0
                self._last_back_t = None
                self._goto(ST_BACK)
            return make_cmd(speed_mps=0.0,
                            steer_norm=-self.escape_dir * self.steer_amp,
                            brake=True)

        # --- BACK: 壁側へ舵を当てたまま後退 ---
        if self.state == ST_BACK:
            now = self.get_clock().now().nanoseconds * 1e-9
            if self._last_back_t is not None:
                # 後ろ向きに動いたぶんだけ数える。abs() だと、壁に押し付けた直後で速度の推定がまだ前向きに
                # 残っている間も「下がった」と数え、実際は動かないまま後退を終えていた (2026-10-13 sim)
                self.back_dist += max(0.0, -self.speed) * (now - self._last_back_t)
            self._last_back_t = now

            dyaw = abs(wrap_pi(self.yaw - self.back_yaw0))
            front_ok = (not math.isfinite(self.front)
                        or self.front > self.clear_dist * 2.0)
            rear = self.rear_clearance()
            rear_blocked = math.isfinite(rear) and rear < self.rear_clear
            enough = self.back_dist >= self.s_min

            # 前も後ろも塞がっているときは、後退を打ち切っても前進できない。
            # その場合は最低限の後退時間だけは粘る (挟まれからの脱出)。
            front_tight = (math.isfinite(self.front)
                           and self.front < self.clear_dist)
            if rear_blocked and front_tight and t < self.back_time * 0.6:
                rear_blocked = False
            if (t > self.back_time or rear_blocked
                    or (enough and (front_ok or dyaw >= self.target_dyaw))):
                if rear_blocked:
                    self.get_logger().warn(
                        f"後方が塞がっている ({rear:.2f}m)。前進へ切り替え")
                self._goto(ST_TURN)
            # 「ぶつかった壁の方向へ舵を切りながら下がる」= 逃げたい側の逆
            return make_cmd(speed_mps=self.back_speed,
                            steer_norm=-self.escape_dir * self.steer_amp)

        # --- TURN: 空いている側へ前進 ---
        if self.state == ST_TURN:
            # 狭所では、元の向き (entry_yaw) に戻った時点で回頭を打ち切る。turn_time 固定だと
            # レーン中央にいた時に元の向きを通り越し、反対側の壁へ寄る
            # (sim 2026-09-19: 幅 0.70 m で車体外周 0.046 m)。
            back_parallel = (self.narrow and t > 0.10
                             and wrap_pi(self.yaw - self.entry_yaw) * self.escape_dir >= 0.0)
            if t > self.turn_time or back_parallel:
                self._goto(ST_VERIFY)
            return make_cmd(speed_mps=self.turn_speed,
                            steer_norm=self.escape_dir * self.steer_amp)

        # --- VERIFY: 実際に進めているか確認 ---
        if self.state == ST_VERIFY:
            front_clear = (not math.isfinite(self.front)
                           or self.front > self.clear_dist)
            moving = self.speed > 0.6 * self.progress_speed
            # 通常はコリドー(カメラ)復帰で「抜けた」と判定するが、トンネル内は
            # lane.valid=False が前提なので左右 ToF のサイドクリアランスで代替する。
            # これを入れないと物理的に壁を離れても永久に成功判定できず、
            # リトライを空振りして total_timeout(=救済ライン超過) に達する。
            if self._lane_usable():
                recovered = self.lane.valid
            else:
                recovered = self._sides_clear()

            if t > self.verify_time:
                if front_clear and moving and recovered:
                    self.get_logger().info("脱出成功")
                    self._goto(ST_DONE)
                    self._publish_done(True)
                else:
                    self.attempt += 1
                    if self.attempt >= self.max_attempts:
                        self.get_logger().error(
                            f"脱出失敗 ({self.attempt}回)。"
                            f"通常走行へ戻します。")
                        self._publish_done(True)
                        self._goto(ST_DONE)
                    else:
                        # 逆方向で再試行 (舵の先出しからやり直す)
                        self.escape_dir *= -1
                        self.get_logger().warn(
                            f"脱出リトライ {self.attempt}/{self.max_attempts} "
                            f"(方向={'左' if self.escape_dir > 0 else '右'})")
                        self._goto(ST_PRESET)

            return make_cmd(speed_mps=self.progress_speed,
                            steer_norm=0.0 if self.narrow else self.escape_dir * 0.2)

        # --- DONE ---
        return make_cmd(speed_mps=self.progress_speed, steer_norm=0.0)


main = spin_controller(RecoveryController)

if __name__ == '__main__':
    main()
