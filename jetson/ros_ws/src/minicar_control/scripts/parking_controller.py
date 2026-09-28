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

枠 (幅 50 cm × 長さ 124 cm) は下辺のピットに x 方向へ 3 つ並び、奥 (y 0) と左右に壁、北が開いている。
車は L1 (y ≈ 1.2) を東へ走ってくる。
  LANE      枠の手前で BT から引き継ぎ、車線に沿って前進し、停止点 (枠の中心 x + 旋回半径) で止まる
  STOP      止まるのを待つ
  PRESET    後退の舵を切っておく
  REVERSE   右へ 90 度バックして北向きになり (後ろが枠)、そのまままっすぐ南へバック。
            経路 (円弧 + 直線) を後退の Pure Pursuit で追う
  SETTLE    後軸が目標に着いた・後ろの超音波が壁を見た・下がれなくなった (壁に当たった) で止め、静定を待つ
  DONE      ESC をディスアーム (自律停止) して完了を通知
枠の左右は車幅 22 cm に対して片側 50 cm 近く余るが、奥行きは全長 47 cm に対して 50 cm しかない。
後ろを奥の壁に着けて止める (壁への接触は OK、白線の上も OK)。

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


ST_LANE, ST_STOP, ST_PRESET, ST_REVERSE, ST_SETTLE, ST_DONE = range(6)
ST_NAMES = {ST_LANE: 'LANE', ST_STOP: 'STOP', ST_PRESET: 'PRESET',
            ST_REVERSE: 'REVERSE', ST_SETTLE: 'SETTLE', ST_DONE: 'DONE'}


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
        d('turn_radius_m', 0.55)       # 後退の旋回半径 (最小 0.47 m に余裕)
        d('rear_overhang_m', 0.15)     # 後軸 (base_link) から後端まで
        d('rear_gap_m', 0.03)          # 後端を奥の壁からこれだけ手前で止める目標
        d('wheelbase_m', 0.21)
        d('max_steer_rad', 0.42)
        d('steer_norm_per_rad', 2.38)
        # --- 速さ ---
        d('lane_speed_mps', 0.8)
        d('lane_decel_mps2', 2.5)      # 停止点までに止まる減速度
        d('reverse_speed_mps', 0.30)
        d('lookahead_fwd_m', 0.6)
        d('lookahead_rev_m', 0.30)
        # --- 引き継ぎの範囲 (停止点からの手前距離) ---
        d('ready_from_m', 3.5)
        d('ready_to_m', 1.2)           # 2 m/s から 2.5 m/s² で止まれる距離 0.8 m + 余裕
        d('ready_max_yaw_rad', 0.6)
        d('ready_lane_band_m', 0.4)
        # --- 止める条件 ---
        d('rear_stop_m', 0.05)         # 後ろの超音波
        d('stall_speed_mps', 0.03)
        d('stall_time_s', 0.6)
        d('stop_speed_mps', 0.05)
        d('preset_s', 0.3)
        d('settle_time_s', 0.8)
        d('total_timeout_s', 45.0)     # 引き継いでから (駐車フェーズ 60 s の内側)
        g = lambda n: self.get_parameter(n).value
        self.slot_cx = [float(v) for v in g('slot_center_x_m')]
        self.back_y = float(g('slot_back_y_m'))
        self.lane_y = float(g('lane_y_m'))
        self.R = float(g('turn_radius_m'))
        self.rear_oh = float(g('rear_overhang_m'))
        self.rear_gap = float(g('rear_gap_m'))
        self.L = float(g('wheelbase_m'))
        self.max_steer = float(g('max_steer_rad'))
        self.steer_scale = float(g('steer_norm_per_rad'))
        self.v_lane = float(g('lane_speed_mps'))
        self.a_dec = float(g('lane_decel_mps2'))
        self.v_rev = float(g('reverse_speed_mps'))
        self.ld_fwd = float(g('lookahead_fwd_m'))
        self.ld_rev = float(g('lookahead_rev_m'))
        self.ready_from = float(g('ready_from_m'))
        self.ready_to = float(g('ready_to_m'))
        self.ready_yaw = float(g('ready_max_yaw_rad'))
        self.ready_band = float(g('ready_lane_band_m'))
        self.rear_stop = float(g('rear_stop_m'))
        self.stall_v = float(g('stall_speed_mps'))
        self.stall_t = float(g('stall_time_s'))
        self.stop_v = float(g('stop_speed_mps'))
        self.preset_t = float(g('preset_s'))
        self.settle_t = float(g('settle_time_s'))
        self.total_timeout = float(g('total_timeout_s'))

        # --- 入力 ---
        self.pose = None            # (x, y, yaw)
        self.speed = 0.0
        self.rear = float('inf')
        self.slot = 1
        self.phase = RaceStatus.PHASE_IDLE

        # --- 状態 (駐車フェーズの間は保つ。脱出などで一度外れても続きから) ---
        self.engaged = False
        self.state = ST_LANE
        self.t_state = 0.0
        self.t_engage = 0.0
        self.t_stall = None
        self.path = []

        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=QoSReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Odometry, '/fusion/odom', self.cb_odom, 20)
        self.create_subscription(Range, '/sensors/sonar_rear',
                                 lambda m: setattr(self, 'rear', m.range), sensor_qos)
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

    def cb_slot(self, msg: UInt8):
        if 1 <= msg.data <= len(self.slot_cx):
            self.slot = int(msg.data)

    def cb_status(self, msg: RaceStatus):
        if msg.phase != RaceStatus.PHASE_PARKING and self.phase == RaceStatus.PHASE_PARKING:
            self.engaged = False          # 次の駐車フェーズは最初から
            self.state = ST_LANE
        self.phase = msg.phase

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- 形 ---------------------------------------------------------
    def _cx(self):
        return self.slot_cx[self.slot - 1]

    def _x_stop(self):
        return self._cx() + self.R

    def _y_end(self):
        return self.back_y + self.rear_oh + self.rear_gap

    def _make_path(self):
        """後退の経路: 停止点から右へ 90 度の円弧 (中心は南) → 枠の中心 x をまっすぐ南へ。"""
        xs, R, yl = self._x_stop(), self.R, self.lane_y
        cx, cy = xs, yl - R
        pts = []
        n = 24
        for k in range(n + 1):
            a = math.pi / 2 + (math.pi / 2) * k / n          # 90° → 180° (反時計回り)
            pts.append((cx + R * math.cos(a), cy + R * math.sin(a)))
        y0 = yl - R
        y1 = self._y_end() - 0.3                             # 先まで伸ばして追従点が尽きないように
        m = max(2, int((y0 - y1) / 0.03))
        for k in range(1, m + 1):
            pts.append((self._cx(), y0 + (y1 - y0) * k / m))
        return pts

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

    def _steer(self, kappa):
        delta = max(-self.max_steer, min(self.max_steer, math.atan(self.L * kappa)))
        return max(-1.0, min(1.0, delta * self.steer_scale))

    def on_activate(self):
        if not self.engaged:
            self.engaged = True
            self.t_engage = self._now()
            self.path = self._make_path()
            self.t_stall = None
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
            v = min(self.v_lane, math.sqrt(max(0.0, 2.0 * self.a_dec * rest)))
            v = max(v, 0.15)
            k = pursuit_curvature(x + self.ld_fwd, self.lane_y, x, y, yaw)
            return make_cmd(speed_mps=v, steer_norm=self._steer(k))

        if self.state == ST_STOP:
            if abs(self.speed) < self.stop_v and t > 0.2:
                self._goto(ST_PRESET)
            return make_cmd(speed_mps=0.0, brake=True)

        if self.state == ST_PRESET:
            if t > self.preset_t:
                self.t_stall = None
                self._goto(ST_REVERSE)
            return make_cmd(speed_mps=0.0, brake=True, steer_norm=self._steer(-1.0 / self.R))

        if self.state == ST_REVERSE:
            reason = None
            if y <= self._y_end():
                reason = f"後軸が目標 y {self._y_end():.2f} に着いた"
            elif math.isfinite(self.rear) and self.rear < self.rear_stop and y < self.lane_y - self.R:
                reason = f"後ろの超音波 {self.rear:.2f} m"
            elif t > 1.0 and abs(self.speed) < self.stall_v:
                if self.t_stall is None:
                    self.t_stall = now
                elif now - self.t_stall > self.stall_t:
                    reason = "下がれない (壁に着いた)"
            else:
                self.t_stall = None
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
            return make_cmd(speed_mps=-self.v_rev, steer_norm=self._steer(k))

        if self.state == ST_SETTLE:
            if t > self.settle_t and abs(self.speed) < self.stop_v:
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
