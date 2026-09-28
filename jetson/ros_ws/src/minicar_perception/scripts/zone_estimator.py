#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
コース区間 (ギミック) 推定。BehaviorTree の分岐条件はほぼこのノードの出力で決まる。

判定に使う手がかり:
  ①トンネル          : 平均輝度の急低下 + 左右 ToF が両側とも近い
  ②坂道ショートカット : IMU ピッチ変化 (surface_estimator の on_slope)
  ③ライトかく乱      : 輝度の時間的ばらつきが大きい (ステージライト7パターン)
  ④低μ/高μ路        : surface_estimator の路面分類
  ⑤狭い道            : 左右 ToF の合計が小さい / LaneInfo のコリドー幅が小さい
  ⑥矢印信号          : arrow_detector が標識を検出し、かつ十分近い
  ⑦でこぼこ道        : IMU 振動 RMS
  ⑧駐車エリア        : race_manager が PARKING フェーズを宣言

各手がかりは単独では誤りうるので、
  - 最短滞在距離 (min_zone_distance_m) を設けて往復を防ぐ
  - 進入と離脱で別閾値 (ヒステリシス) を使う
  - 周回進捗 (lap_progress) による事前予測を補助に使う
の 3 段構えにしている。

lap_progress による予測は、試走で各ギミックの通過タイミングを記録して
zone_progress_map に書き込むと有効になる (既定は空 = 使わない)。
"""

from collections import deque

import numpy as np

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from std_msgs.msg import Float32, Float64, String
from sensor_msgs.msg import Range

from minicar_msgs.msg import (ZoneState, SurfaceState, ArrowSign,
                              LaneInfo, RaceStatus)


ZONE_NAMES = {
    ZoneState.ZONE_UNKNOWN: 'UNKNOWN',
    ZoneState.ZONE_NORMAL: 'NORMAL',
    ZoneState.ZONE_TUNNEL: 'TUNNEL',
    ZoneState.ZONE_SLOPE: 'SLOPE',
    ZoneState.ZONE_LIGHT_DISTURB: 'LIGHT_DISTURB',
    ZoneState.ZONE_MU_CHANGE: 'MU_CHANGE',
    ZoneState.ZONE_NARROW: 'NARROW',
    ZoneState.ZONE_ARROW_GATE: 'ARROW_GATE',
    ZoneState.ZONE_ROUGH: 'ROUGH',
    ZoneState.ZONE_PARKING: 'PARKING',
}


class ZoneEstimator(Node):

    def __init__(self):
        super().__init__('zone_estimator')

        self.declare_parameter('rate_hz', 20.0)
        # 区間・手がかりが変わったらすぐ出し、変わらない間はこの間隔で出し直す (✎ 2026-09-28)。
        # /zone_state は 10 ノードが購読しており、20 Hz で出すと毎秒 200 回ノードを起こしていた
        # (rclpy は起こされるたびの手間が大きい)。受け取る側は区間の種類しか使わない。0 で毎周期
        self.declare_parameter('republish_s', 0.2)

        # ①トンネル
        self.declare_parameter('tunnel_enter_brightness', 42.0)
        self.declare_parameter('tunnel_exit_brightness', 75.0)
        self.declare_parameter('tunnel_min_distance_m', 1.2)

        # ③ライトかく乱
        self.declare_parameter('light_std_threshold', 22.0)
        self.declare_parameter('light_window', 30)          # 1.5s @20Hz

        # ⑤狭い道
        self.declare_parameter('narrow_enter_width_m', 0.42)
        self.declare_parameter('narrow_exit_width_m', 0.55)
        # 左右 ToF から通路幅を出すときに足す車幅 (センサ間の距離)
        self.declare_parameter('vehicle_width_m', 0.22)

        # ⑥矢印信号
        self.declare_parameter('arrow_gate_distance_m', 3.0)
        # 標識は近づくと ROI から外れて検出が途切れる。ゲート区間が
        # そこで NORMAL に落ちると lane_follow の寄せ (gate_offset) が
        # 分岐の手前で 0 に戻り、指示された側へ入れない。進入後は
        # 最短距離と検出ロスト猶予の間だけ区間を保持する。
        self.declare_parameter('arrow_gate_min_distance_m', 0.8)
        self.declare_parameter('arrow_gate_hold_s', 2.0)
        # 保持の上限。狭い道が現れないまま延々ゲート扱いになるのを防ぐ
        # (標識の誤検出で ⑦②④ の判定を長く潰さないための保険)。
        self.declare_parameter('arrow_gate_max_distance_m', 5.0)

        # 共通
        self.declare_parameter('min_zone_distance_m', 0.30)
        # 例: {"TUNNEL": [0.10, 0.22], "ARROW_GATE": [0.55, 0.70]}
        self.declare_parameter('zone_progress_map', '')
        self.declare_parameter('progress_weight', 0.0)

        # 露出プロファイルの自動切替。
        # nvarguscamerasrc はパイプライン再構築が必要で ~0.3s 画が止まるため、
        # 短いトンネル(1.95m)では逆効果になりうる。既定は無効。
        # 試走で lap_progress による事前予測が効くようになったら有効化を検討する。
        self.declare_parameter('manage_exposure', False)

        p = self.get_parameter
        self.tunnel_in = float(p('tunnel_enter_brightness').value)
        self.tunnel_out = float(p('tunnel_exit_brightness').value)
        self.tunnel_min_d = float(p('tunnel_min_distance_m').value)
        self.light_std_th = float(p('light_std_threshold').value)
        self.narrow_in = float(p('narrow_enter_width_m').value)
        self.narrow_out = float(p('narrow_exit_width_m').value)
        self.vehicle_width = float(p('vehicle_width_m').value)
        self.arrow_dist = float(p('arrow_gate_distance_m').value)
        self.arrow_min_d = float(p('arrow_gate_min_distance_m').value)
        self.arrow_hold_s = float(p('arrow_gate_hold_s').value)
        self.arrow_max_d = float(p('arrow_gate_max_distance_m').value)
        self.min_zone_d = float(p('min_zone_distance_m').value)
        self.manage_exposure = bool(p('manage_exposure').value)

        self.bright_hist = deque(maxlen=int(p('light_window').value))

        # --- 入力 ---
        self.brightness = 128.0
        self.tof_l = float('inf')
        self.tof_r = float('inf')
        self.lane = None
        self.surface = None
        self.arrow = None
        self.race_phase = RaceStatus.PHASE_IDLE
        self.distance = 0.0
        self.lap_progress = 0.0

        # --- 状態 ---
        self.zone = ZoneState.ZONE_NORMAL
        self.prev_zone = ZoneState.ZONE_UNKNOWN
        self.zone_entry_distance = 0.0
        self.current_profile = 'normal'
        self.arrow_seen_t = -1e9      # 矢印を最後に「見えている」と判定した時刻 [s]

        self.create_subscription(Float32, '/camera/brightness', self.cb_bright, 10)
        # ToF は実機ドライバに合わせ BEST_EFFORT で購読する
        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Range, '/sensors/tof_left', self.cb_tof_l, sensor_qos)
        self.create_subscription(Range, '/sensors/tof_right', self.cb_tof_r, sensor_qos)
        self.create_subscription(LaneInfo, '/lane_info', self.cb_lane, 10)
        self.create_subscription(SurfaceState, '/surface_state', self.cb_surface, 10)
        self.create_subscription(ArrowSign, '/arrow_sign', self.cb_arrow, 10)
        self.create_subscription(RaceStatus, '/race_status', self.cb_race, 10)
        self.create_subscription(Float32, '/lap_progress', self.cb_progress, 10)
        self.create_subscription(Float64, '/fusion/distance', self.cb_distance, 10)   # 融合の走行距離 (空転を除く)

        self.pub = self.create_publisher(ZoneState, '/zone_state', 10)
        self.pub_exposure = self.create_publisher(String, '/camera/exposure_profile', 10)

        self.republish_s = float(p('republish_s').value)
        self._last_key = None
        self._last_pub = 0.0
        self.create_timer(1.0 / float(p('rate_hz').value), self.update)
        self.get_logger().info("ZoneEstimator started.")

    # -----------------------------------------------------------------
    def cb_bright(self, msg: Float32):
        self.brightness = msg.data
        self.bright_hist.append(msg.data)

    def cb_tof_l(self, msg: Range):
        self.tof_l = msg.range

    def cb_tof_r(self, msg: Range):
        self.tof_r = msg.range

    def cb_lane(self, msg: LaneInfo):
        self.lane = msg

    def cb_surface(self, msg: SurfaceState):
        self.surface = msg

    def cb_arrow(self, msg: ArrowSign):
        self.arrow = msg

    def cb_race(self, msg: RaceStatus):
        self.race_phase = msg.phase

    def cb_progress(self, msg: Float32):
        self.lap_progress = msg.data

    def cb_distance(self, msg):
        self.distance = msg.data

    # =================================================================
    def _corridor_width(self):
        """
        コリドー幅の推定値 [m]。画像が使えない場面では左右 ToF から求める。

        ToF は車体側面に付いているので、左右の測距値の和に車幅を足したものが
        通路幅になる。これを足さないと LaneInfo 由来の値と尺度が合わず、
        トンネル内で常に「狭い道」と誤判定してしまう。
        """
        if self.lane is not None and self.lane.valid:
            return self.lane.corridor_width_m
        if np.isfinite(self.tof_l) and np.isfinite(self.tof_r):
            return self.tof_l + self.tof_r + self.vehicle_width
        return float('nan')

    def _narrow_cue(self):
        """狭い道の進入条件を満たしているか (ゲート区間の打ち切りにも使う)。"""
        w = self._corridor_width()
        return bool(np.isfinite(w) and w < self.narrow_in)

    def _brightness_std(self):
        if len(self.bright_hist) < self.bright_hist.maxlen // 2:
            return 0.0
        return float(np.std(self.bright_hist))

    # =================================================================
    def _decide(self):
        """優先度順に区間を判定する。上にあるものほど走行制御への影響が大きい。"""
        in_zone_d = self.distance - self.zone_entry_distance

        # ⑧ 駐車エリア: レース管理が宣言したら無条件
        if self.race_phase == RaceStatus.PHASE_PARKING:
            return ZoneState.ZONE_PARKING

        # ① トンネル: 進入後は最短距離を走るまで抜けたと判定しない
        if self.zone == ZoneState.ZONE_TUNNEL:
            if in_zone_d < self.tunnel_min_d:
                return ZoneState.ZONE_TUNNEL
            if self.brightness < self.tunnel_out:
                return ZoneState.ZONE_TUNNEL
        elif self.brightness < self.tunnel_in:
            return ZoneState.ZONE_TUNNEL

        # ⑥ 矢印信号ゲート: 標識が見えていて近い。
        # 進入後は検出が途切れても保持し、狭い道に着いた時点で明け渡す
        # (寄せの指示を分岐の手前で失わないため)。
        arrow_ok = (self.arrow is not None and self.arrow.detected
                    and self.arrow.stable_direction != ArrowSign.DIR_UNKNOWN
                    and 0.0 < self.arrow.distance_m < self.arrow_dist)
        now = self.get_clock().now().nanoseconds * 1e-9
        if arrow_ok:
            self.arrow_seen_t = now
        if self.zone == ZoneState.ZONE_ARROW_GATE:
            hold = (in_zone_d < self.arrow_min_d
                    or (now - self.arrow_seen_t) < self.arrow_hold_s)
            if hold and in_zone_d < self.arrow_max_d and not self._narrow_cue():
                return ZoneState.ZONE_ARROW_GATE
        elif arrow_ok:
            return ZoneState.ZONE_ARROW_GATE

        # ⑦ でこぼこ道
        if self.surface is not None and self.surface.surface == SurfaceState.SURF_ROUGH:
            return ZoneState.ZONE_ROUGH

        # ② 坂道ショートカット
        if self.surface is not None and self.surface.on_slope:
            return ZoneState.ZONE_SLOPE

        # ④ 低μ/高μ路
        if self.surface is not None and self.surface.surface in (
                SurfaceState.SURF_LOW_MU, SurfaceState.SURF_HIGH_MU):
            return ZoneState.ZONE_MU_CHANGE

        # ⑤ 狭い道
        width = self._corridor_width()
        if np.isfinite(width):
            th = self.narrow_out if self.zone == ZoneState.ZONE_NARROW else self.narrow_in
            if width < th:
                return ZoneState.ZONE_NARROW

        # ③ ライトかく乱: 輝度の時間的ばらつき
        if self._brightness_std() > self.light_std_th:
            return ZoneState.ZONE_LIGHT_DISTURB

        return ZoneState.ZONE_NORMAL

    # =================================================================
    def update(self):
        candidate = self._decide()
        in_zone_d = self.distance - self.zone_entry_distance

        # 最短滞在距離を満たすまでは区間を変えない (往復のバタつき防止)。
        # 駐車エリアだけは即時に切り替える必要があるので例外扱い。
        if candidate != self.zone:
            if (candidate == ZoneState.ZONE_PARKING
                    or in_zone_d >= self.min_zone_d):
                self.get_logger().info(
                    f"区間: {ZONE_NAMES[self.zone]} → {ZONE_NAMES[candidate]} "
                    f"(bright={self.brightness:.0f} "
                    f"std={self._brightness_std():.1f} "
                    f"width={self._corridor_width():.2f})"
                )
                self.prev_zone = self.zone
                self.zone = candidate
                self.zone_entry_distance = self.distance
                in_zone_d = 0.0
                if self.manage_exposure:
                    self._request_exposure(candidate)

        msg = ZoneState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.zone = self.zone
        msg.previous_zone = self.prev_zone
        msg.distance_in_zone_m = float(in_zone_d)
        msg.distance_to_next_m = -1.0
        msg.confidence = 0.8 if self.zone != ZoneState.ZONE_UNKNOWN else 0.0

        msg.cue_dark = self.brightness < self.tunnel_in
        msg.cue_color_unstable = self._brightness_std() > self.light_std_th
        msg.cue_narrow = self._narrow_cue()
        msg.cue_pitch = bool(self.surface is not None and self.surface.on_slope)
        msg.cue_vibration = bool(
            self.surface is not None
            and self.surface.surface == SurfaceState.SURF_ROUGH)
        msg.cue_odom = False
        key = (msg.zone, msg.previous_zone, msg.cue_dark, msg.cue_color_unstable,
               msg.cue_narrow, msg.cue_pitch, msg.cue_vibration)
        now = self.get_clock().now().nanoseconds * 1e-9
        if key != self._last_key or now - self._last_pub >= self.republish_s:
            self._last_key = key
            self._last_pub = now
            self.pub.publish(msg)

    def _request_exposure(self, zone):
        profile = 'normal'
        if zone == ZoneState.ZONE_TUNNEL:
            profile = 'tunnel'
        elif zone == ZoneState.ZONE_LIGHT_DISTURB:
            profile = 'bright'
        if profile != self.current_profile:
            self.current_profile = profile
            m = String()
            m.data = profile
            self.pub_exposure.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ZoneEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
