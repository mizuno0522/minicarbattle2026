#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
逆向きにされたときの切り返し (3 点ターン) コントローラ。

他車に押されて回され、コースの進行方向と逆を向くと、MPPI は自分で向きを
戻せない。向きのコスト (w_head * Δψ²) は Δψ = ±180° の近くで左右どちらへ
回っても同じだけしか減らず、予測の地平 (約 1.5 m) の中で U ターンも
収まらないので、逆向きのまま走り続ける (sim 2026-09-28: 180° 回された後
14 s・約 1/4 周を逆走し、広い所でやっと向きを変えた。逆走は救済の対象)。

ここでは、ルートの参照 (/route/reference、車体座標) から「進むべき方向」との
角度差 e を求め、e を減らす向きへ全舵で前進と後退を交互にくり返す。
  前進: 舵 +dir・後退: 舵 -dir。どちらも車体は同じ向き (dir) に回る。
  前が詰まったら (超音波・曲がる側の ToF) 後退へ、後ろが詰まったら前進へ。
  |e| が done_angle 以下になったら完了を知らせる (BT が通常走行へ戻す)。
  total_timeout_s を超えても完了を知らせる (閉じ込められない)。

入力: /route/reference (nav_msgs/Path・車体座標), /route/status,
      /sensors/sonar_front, /sensors/sonar_rear, /sensors/tof_left, /sensors/tof_right
出力: /drive_cmd (ControllerBase), /behavior/turnaround_done (Bool)
"""

import math

from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Bool, String
from sensor_msgs.msg import Range
from nav_msgs.msg import Path

from controller_base import (ControllerBase, make_cmd, spin_controller,
                             PRIORITY_RECOVERY)

ST_PRESET, ST_FWD, ST_BACK, ST_DONE = range(4)
ST_NAMES = {ST_PRESET: 'PRESET', ST_FWD: 'FWD', ST_BACK: 'BACK', ST_DONE: 'DONE'}


def heading_error(ref_xy, look_m):
    """車体座標の参照点列から、look_m 先の点の方向 (rad)。点が無ければ None。"""
    if not ref_xy:
        return None
    s = 0.0
    px, py = ref_xy[0]
    for x, y in ref_xy[1:]:
        s += math.hypot(x - px, y - py)
        px, py = x, y
        if s >= look_m:
            break
    return math.atan2(py, px)


class TurnaroundController(ControllerBase):

    def __init__(self):
        super().__init__('turnaround_controller', 'turnaround',
                         PRIORITY_RECOVERY, rate_hz=30.0)
        self.required_inputs = {'/route/reference', '/sensors/tof_left', '/sensors/tof_right'}  # 選ばれてからそろうまで待つ入力 (controller_base)
        d = self.declare_parameter
        d('look_ahead_m', 0.6)          # 進むべき方向を取る参照点の距離
        d('done_angle_rad', 0.78)       # 約 45 度以内になったら完了
        d('fwd_speed_mps', 0.35)
        d('back_speed_mps', -0.35)
        d('steer', 1.0)                 # 全舵
        d('fwd_max_s', 1.5)
        d('back_max_s', 1.2)
        d('preset_s', 0.15)             # 前後を切り替える前に舵を切り切る待ち
        d('front_stop_m', 0.25)         # 前方がこれ以下で後退へ
        d('side_stop_m', 0.06)          # 曲がる側の ToF がこれ以下で後退へ
        d('rear_stop_m', 0.12)          # 後方がこれ以下で前進へ
        d('rear_corner_margin_m', 0.05) # recovery_controller と同じ (舵を切った後退は角が先に当たる)
        d('total_timeout_s', 8.0)
        d('tie_angle_rad', 2.62)        # 約 150 度より後ろ向きなら、回る向きを空きで決める
        g = lambda n: self.get_parameter(n).value
        self.look = float(g('look_ahead_m'))
        self.done_angle = float(g('done_angle_rad'))
        self.v_fwd = float(g('fwd_speed_mps'))
        self.v_back = float(g('back_speed_mps'))
        self.steer = float(g('steer'))
        self.fwd_max = float(g('fwd_max_s'))
        self.back_max = float(g('back_max_s'))
        self.preset = float(g('preset_s'))
        self.front_stop = float(g('front_stop_m'))
        self.side_stop = float(g('side_stop_m'))
        self.rear_stop = float(g('rear_stop_m'))
        self.rear_margin = float(g('rear_corner_margin_m'))
        self.total_timeout = float(g('total_timeout_s'))
        self.tie_angle = float(g('tie_angle_rad'))

        self.ref = None
        self.front = self.rear = self.tof_l = self.tof_r = float('inf')
        self.state = ST_DONE
        self.next_state = ST_FWD
        self.t_state = 0.0
        self.t_entry = 0.0
        self.dir = 1
        self.n_switch = 0

        q = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                       history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_input(Path, '/route/reference', self.cb_ref, 1)
        self.create_input(Range, '/sensors/sonar_front',
                                 lambda m: setattr(self, 'front', m.range), q)
        self.create_input(Range, '/sensors/sonar_rear',
                                 lambda m: setattr(self, 'rear', m.range), q)
        self.create_input(Range, '/sensors/tof_left',
                                 lambda m: setattr(self, 'tof_l', m.range), q)
        self.create_input(Range, '/sensors/tof_right',
                                 lambda m: setattr(self, 'tof_r', m.range), q)
        self.pub_done = self.create_publisher(Bool, '/behavior/turnaround_done', 10)
        self.pub_state = self.create_publisher(String, '/behavior/turnaround_state', 10)

    # -----------------------------------------------------------------
    def cb_ref(self, msg: Path):
        self.ref = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _goto(self, st):
        self.state = st
        self.t_state = self._now()
        m = String()
        m.data = ST_NAMES[st]
        self.pub_state.publish(m)

    def _done(self, v):
        m = Bool()
        m.data = bool(v)
        self.pub_done.publish(m)

    def _front_blocked(self):
        side = self.tof_l if self.dir > 0 else self.tof_r
        return ((math.isfinite(self.front) and self.front < self.front_stop)
                or (math.isfinite(side) and side < self.side_stop))

    def _rear_blocked(self):
        return math.isfinite(self.rear) and self.rear - self.rear_margin < self.rear_stop

    # -----------------------------------------------------------------
    def _choose_dir(self, e):
        """
        回る向き。真後ろに近い (|e| > tie_angle) ときは左右どちらでもほぼ同じ角度なので、
        前進で鼻先が向かう側が空いている方 (左右 ToF の大きい方) へ回る。
        壁に寄った状態で壁側へ回すと、前進のたびに鼻先が壁に当たって押し戻され、
        向きが変わらない (sim: 8 s 回して差 150 度 → 164 度でタイムアウト)。
        """
        if e is None:
            return 1
        if abs(e) > self.tie_angle:
            l = self.tof_l if math.isfinite(self.tof_l) else 2.0
            r = self.tof_r if math.isfinite(self.tof_r) else 2.0
            if abs(l - r) > 0.05:
                return 1 if l > r else -1
        return 1 if e >= 0.0 else -1

    def on_activate(self):
        e = heading_error(self.ref, self.look)
        self.dir = self._choose_dir(e)
        self.t_entry = self._now()
        self.n_switch = 0
        self.next_state = ST_BACK if self._front_blocked() else ST_FWD
        self._goto(ST_PRESET)
        self._done(False)
        self.get_logger().warn(
            f"切り返し開始: 進むべき方向との差 {math.degrees(e) if e is not None else float('nan'):+.0f} 度、"
            f"{'左' if self.dir > 0 else '右'}回り (ToF 左 {self.tof_l:.2f} / 右 {self.tof_r:.2f} m)")

    def on_deactivate(self):
        self._done(False)

    def compute(self):
        now = self._now()
        t = now - self.t_state
        e = heading_error(self.ref, self.look)
        if self.state != ST_DONE:
            if e is not None and abs(e) <= self.done_angle:
                self.get_logger().info(
                    f"切り返し完了 ({now - self.t_entry:.1f} s・切り返し {self.n_switch} 回、差 {math.degrees(e):+.0f} 度)")
                self._goto(ST_DONE)
                self._done(True)
            elif now - self.t_entry > self.total_timeout:
                self.get_logger().error("切り返しがタイムアウト。通常走行へ戻す")
                self._goto(ST_DONE)
                self._done(True)
        if self.state == ST_DONE:
            return make_cmd(speed_mps=0.2, steer_norm=0.0)

        if self.state == ST_PRESET:
            if t > self.preset:
                self._goto(self.next_state)
            s = self.dir * self.steer * (1.0 if self.next_state == ST_FWD else -1.0)
            return make_cmd(speed_mps=0.0, steer_norm=s, brake=True)

        if self.state == ST_FWD:
            if t > self.fwd_max or (t > 0.1 and self._front_blocked()):
                self.next_state = ST_BACK
                self.n_switch += 1
                self._goto(ST_PRESET)
            return make_cmd(speed_mps=self.v_fwd, steer_norm=self.dir * self.steer)

        # ST_BACK
        if t > self.back_max or (t > 0.1 and self._rear_blocked()):
            self.next_state = ST_FWD
            self.n_switch += 1
            self._goto(ST_PRESET)
        return make_cmd(speed_mps=self.v_back, steer_norm=-self.dir * self.steer)


main = spin_controller(TurnaroundController)

if __name__ == '__main__':
    main()
