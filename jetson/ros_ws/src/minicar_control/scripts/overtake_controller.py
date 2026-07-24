#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
他車回避・追い越しコントローラ (決勝ラウンドの3台同時走行)。

方針 (ユーザー承認済み):
  - 余地があれば抜く、なければ後追い (安全と周回数のバランス型)
  - 接触は避けるが軽微接触は許容 (レギュレーションは車両接触を禁じていない)
  - lane_follow に機能を詰め込まず、追い越し中は自前の Stanley 制御を持つ

コリドー追従の中心線は lane_info から得つつ、追い越し中は中心から横に
オフセットした線を目標にする。オフセット量は他車の左右の空き (gap) を見て、
広い側へ車幅ぶん寄せる。

状態遷移:
  FOLLOW   抜く余地がない → 前車の手前で車速を合わせて追走 (追突回避)。
           完全停止はしない (止まると救済扱い)。
  COMMIT   gap_left か gap_right が十分 → 広い側へオフセットして加速。
  PASSING  併走中 (他車が真横)。オフセット維持、ステア過敏を抑える。
  RETURN   他車が後方に消えた → オフセットを戻して中心へ復帰し完了。

lane_info が無効な場面 (トンネル等) では、そもそも他車枝より上位の
壁沿い/脱出が選ばれるため、ここでは lane_info 有効を前提にしてよい。
ただし保険として lane_info が切れたら前車追従の直進低速にフォールバックする。
"""

import math

from std_msgs.msg import String, Float32
from nav_msgs.msg import Odometry

from minicar_msgs.msg import LaneInfo, OpponentInfo

from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_OVERTAKE)


ST_FOLLOW = 0
ST_COMMIT = 1
ST_PASSING = 2
ST_RETURN = 3

ST_NAMES = {ST_FOLLOW: 'FOLLOW', ST_COMMIT: 'COMMIT',
            ST_PASSING: 'PASSING', ST_RETURN: 'RETURN'}


class OvertakeController(ControllerBase):

    def __init__(self):
        super().__init__('overtake_controller', 'overtake',
                         PRIORITY_OVERTAKE, rate_hz=30.0)

        # --- Stanley (lane_follow と同じ舵取り) ---
        self.declare_parameter('stanley_k', 1.6)
        self.declare_parameter('stanley_eps', 0.5)
        self.declare_parameter('heading_gain', 0.9)
        self.declare_parameter('max_steer_rad', 0.42)
        self.declare_parameter('steer_norm_per_rad', 2.38)

        # --- 速度 ---
        self.declare_parameter('v_pass', 1.8)          # 追い越し時の目標速度
        self.declare_parameter('v_follow_min', 0.35)   # 追走時の下限 (止まらない)
        self.declare_parameter('follow_gap_m', 0.35)   # 追走で保つ車間
        self.declare_parameter('follow_kp', 1.2)       # 車間誤差 → 速度

        # --- 追い越し判断 ---
        # 他車の横に、車幅 + マージン ぶんの空きがあれば抜けると判断する
        self.declare_parameter('vehicle_width_m', 0.22)
        self.declare_parameter('pass_clearance_m', 0.10)
        self.declare_parameter('commit_offset_m', 0.20)   # 寄せる横オフセット量
        self.declare_parameter('offset_slew_mps', 0.6)    # オフセットの変化率 [m/s]
        # 相手がこれより速い (closing がマイナス方向に大) なら追い越しを諦める
        self.declare_parameter('min_closing_for_pass', -0.15)
        self.declare_parameter('return_clear_distance_m', 0.6)
        self.declare_parameter('opponent_timeout_s', 0.5)
        self.declare_parameter('lane_timeout_s', 0.5)

        p = self.get_parameter
        self.k = float(p('stanley_k').value)
        self.eps = float(p('stanley_eps').value)
        self.h_gain = float(p('heading_gain').value)
        self.max_steer = float(p('max_steer_rad').value)
        self.steer_scale = float(p('steer_norm_per_rad').value)
        self.v_pass = float(p('v_pass').value)
        self.v_follow_min = float(p('v_follow_min').value)
        self.follow_gap = float(p('follow_gap_m').value)
        self.follow_kp = float(p('follow_kp').value)
        self.veh_w = float(p('vehicle_width_m').value)
        self.pass_clear = float(p('pass_clearance_m').value)
        self.commit_offset = float(p('commit_offset_m').value)
        self.offset_slew = float(p('offset_slew_mps').value)
        self.min_closing = float(p('min_closing_for_pass').value)
        self.return_clear = float(p('return_clear_distance_m').value)
        self.opp_timeout = float(p('opponent_timeout_s').value)
        self.lane_timeout = float(p('lane_timeout_s').value)

        self.needed_gap = self.veh_w + self.pass_clear

        # --- 入力 ---
        self.lane = None
        self.lane_time = None
        self.opp = None
        self.opp_time = None
        self.speed = 0.0

        # --- 状態 ---
        self.state = ST_FOLLOW
        self.pass_side = 0          # +1: 左へ / -1: 右へ
        self.cur_offset = 0.0       # 現在の横オフセット [m] (スルー制限付き)
        self.last_update = None

        self.create_subscription(LaneInfo, '/lane_info', self.cb_lane, 10)
        self.create_subscription(OpponentInfo, '/opponent_info', self.cb_opp, 10)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)

        self.pub_state = self.create_publisher(String, '/behavior/overtake_state', 10)
        self.pub_offset = self.create_publisher(Float32, '/control/overtake_offset', 10)

    # -----------------------------------------------------------------
    def cb_lane(self, msg: LaneInfo):
        self.lane = msg
        self.lane_time = self.get_clock().now()

    def cb_opp(self, msg: OpponentInfo):
        self.opp = msg
        self.opp_time = self.get_clock().now()

    def cb_odom(self, msg: Odometry):
        self.speed = msg.twist.twist.linear.x

    def on_activate(self):
        self.state = ST_FOLLOW
        self.pass_side = 0
        self.cur_offset = 0.0
        self.last_update = None

    def on_deactivate(self):
        self.cur_offset = 0.0

    # -----------------------------------------------------------------
    def _fresh(self, t, timeout):
        if t is None:
            return False
        return (self.get_clock().now() - t).nanoseconds * 1e-9 < timeout

    def _opp_valid(self):
        return (self.opp is not None and self._fresh(self.opp_time, self.opp_timeout)
                and self.opp.detected)

    def _dt(self):
        now = self.get_clock().now()
        dt = 0.033
        if self.last_update is not None:
            dt = max(1e-3, (now - self.last_update).nanoseconds * 1e-9)
        self.last_update = now
        return dt

    def _choose_side(self):
        """空きの広い側を返す。同程度なら他車の反対側へ。"""
        gl, gr = self.opp.gap_left_m, self.opp.gap_right_m
        can_left = gl >= self.needed_gap
        can_right = gr >= self.needed_gap
        if can_left and can_right:
            return +1 if gl >= gr else -1
        if can_left:
            return +1
        if can_right:
            return -1
        return 0

    # =================================================================
    def compute(self):
        dt = self._dt()

        # lane_info が切れたら前車追従の低速直進で保険
        if self.lane is None or not self._fresh(self.lane_time, self.lane_timeout) \
                or not self.lane.valid:
            self.cur_offset = self._slew(self.cur_offset, 0.0, self.offset_slew * dt)
            return make_cmd(speed_mps=self.v_follow_min,
                            steer_norm=0.0)

        # 他車が消えた → 中心へ戻して完了 (BT が枝を抜ける)
        if not self._opp_valid():
            self.state = ST_RETURN
            self.cur_offset = self._slew(self.cur_offset, 0.0, self.offset_slew * dt)
            self._pub()
            return self._drive(self.cur_offset, self.v_pass)

        # --- 状態遷移 ---
        self._transition()

        # --- 目標オフセットと速度 ---
        if self.state == ST_FOLLOW:
            target_offset = 0.0
            speed = self._follow_speed()
        elif self.state in (ST_COMMIT, ST_PASSING):
            target_offset = self.pass_side * self.commit_offset
            speed = self.v_pass
        else:  # RETURN
            target_offset = 0.0
            speed = self.v_pass

        # オフセットはスルー制限で滑らかに動かす (急な横移動でスピンさせない)
        self.cur_offset = self._slew(self.cur_offset, target_offset,
                                     self.offset_slew * dt)
        self._pub()
        return self._drive(self.cur_offset, speed)

    # =================================================================
    def _transition(self):
        opp = self.opp
        d = opp.distance_m

        if self.state == ST_FOLLOW:
            side = self._choose_side()
            pass_worth = opp.closing_speed_mps > self.min_closing
            if side != 0 and pass_worth:
                self.pass_side = side
                self.state = ST_COMMIT
                self.get_logger().info(
                    f"追い越し開始: {'左' if side > 0 else '右'}へ "
                    f"(gapL={opp.gap_left_m:.2f} gapR={opp.gap_right_m:.2f})")

        elif self.state == ST_COMMIT:
            # 他車が真横〜後方に来たら PASSING へ
            if opp.rel_position != OpponentInfo.RELPOS_AHEAD or d < 0.25:
                self.state = ST_PASSING
            # 途中で空きが消えたら追走へ戻す
            elif self._choose_side() == 0:
                self.state = ST_FOLLOW

        elif self.state == ST_PASSING:
            # 他車が十分後方に離れた
            if d > self.return_clear or not opp.detected:
                self.state = ST_RETURN
                self.get_logger().info("追い越し完了 → 復帰")

        elif self.state == ST_RETURN:
            if abs(self.cur_offset) < 0.03:
                self.state = ST_FOLLOW

    def _follow_speed(self):
        """前車との車間を follow_gap に保つ。止まらないよう下限を設ける。"""
        d = self.opp.distance_m
        err = d - self.follow_gap
        v = self.opp.rel_speed_mps + self.follow_kp * err
        return max(self.v_follow_min, min(self.v_pass, v))

    # =================================================================
    def _drive(self, offset, speed):
        """中心線から offset だけ横にずらした線を Stanley 追従する。"""
        # cross_track_error は「中心へ戻す」向き。offset を引くと目標線がずれる。
        cte = self.lane.cross_track_error_m - offset
        he = self.lane.heading_error_rad
        v = max(abs(self.speed), 0.15)
        steer = self.h_gain * he + math.atan2(self.k * cte, v + self.eps)
        steer = max(-self.max_steer, min(self.max_steer, steer))
        return make_cmd(speed_mps=speed,
                        steer_norm=max(-1.0, min(1.0, steer * self.steer_scale)))

    @staticmethod
    def _slew(cur, target, max_delta):
        d = target - cur
        if d > max_delta:
            return cur + max_delta
        if d < -max_delta:
            return cur - max_delta
        return target

    def _pub(self):
        s = String()
        s.data = ST_NAMES[self.state]
        self.pub_state.publish(s)
        o = Float32()
        o.data = float(self.cur_offset)
        self.pub_offset.publish(o)


main = spin_controller(OvertakeController)

if __name__ == '__main__':
    main()
