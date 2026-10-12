#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
レース進行管理。BehaviorTree の最上位の分岐条件 (フェーズ) を決める。

予選ラウンド (タイムアタック):
  - 1 台ずつ走行、ライン1 がスタート＆ゴール
  - 3 周の走行時間を競う。10 分間なら何度でも再トライ可
  - 手動復帰ペナルティ +5s/回 (記録となる 3 周内でカウント)。審判が付けるもので、
    車載の自動復帰 (recovery_count) はペナルティではない

決勝ラウンド (レース):
  - 3 台同時、3 分間の周回数を競う
  - 1回戦は予選順位順にライン3,2,1 からスタート
  - 3 分経過後、1 分以内に駐車チャレンジ (スタートと同番号の枠へ / +2周)
  - 矢印指示側の狭い道通過で +0.5周/回
  - 手動復帰ペナルティ △0.5周/回

スタートは /run トピック (True) で切る。
外部からの走行制御はレギュレーション違反になるため、
/run はスタート合図の 1 回のみ人が送る運用とし、以降は車載で完結させる。
"""

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy,
                       QoSReliabilityPolicy)

# レース開始時に 1 回だけ送る制御トピック用。遅れて起動した購読者にも
# 最後の値が届く (latched)。購読側も同じ durability にしないと効かない。
LATCHED = QoSProfile(depth=1,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=QoSReliabilityPolicy.RELIABLE,
                     history=QoSHistoryPolicy.KEEP_LAST)

from std_msgs.msg import Bool, Int32, Float32, Float64, UInt8, String

from minicar_msgs.msg import RaceStatus, ZoneState


MODE_MAP = {'idle': RaceStatus.MODE_IDLE,
            'qualify': RaceStatus.MODE_QUALIFY,
            'final': RaceStatus.MODE_FINAL}


class RaceManager(Node):

    def __init__(self):
        super().__init__('race_manager')

        self.declare_parameter('mode', 'qualify')       # qualify | final
        self.declare_parameter('start_lane', 1)         # 1/2/3 → 駐車枠 P1/P2/P3
        self.declare_parameter('qualify_laps', 3)
        self.declare_parameter('final_duration_s', 180.0)
        self.declare_parameter('parking_duration_s', 60.0)
        self.declare_parameter('rate_hz', 10.0)
        # 決勝でも駐車チャレンジをしない (周回優先) 場合に false
        self.declare_parameter('do_parking', True)

        p = self.get_parameter
        self.mode = MODE_MAP.get(str(p('mode').value).lower(),
                                 RaceStatus.MODE_QUALIFY)
        self.start_lane = int(p('start_lane').value)
        self.qualify_laps = int(p('qualify_laps').value)
        self.final_duration = float(p('final_duration_s').value)
        self.parking_duration = float(p('parking_duration_s').value)
        self.do_parking = bool(p('do_parking').value)

        # --- 状態 ---
        self.phase = RaceStatus.PHASE_IDLE
        self.run_flag = False
        self.start_time = None
        self.parking_start_time = None
        self.lap_count = 0
        self.lap_progress = 0.0
        self.distance = 0.0
        self.last_lap_time = 0.0
        self.best_lap_time = 0.0
        self.parking_completed = False
        self.parking_timeout = False
        self.recovery_count = 0
        self.arrow_bonus = 0

        self._prev_zone = ZoneState.ZONE_UNKNOWN

        # --- Subscriber ---
        self.create_subscription(Bool, '/run', self.cb_run, 10)
        self.create_subscription(Int32, '/lap_count', self.cb_lap, 10)
        self.create_subscription(Float32, '/lap_progress', self.cb_progress, 10)
        self.create_subscription(Float32, '/last_lap_time', self.cb_lap_time, 10)
        self.create_subscription(Float64, '/distance', self.cb_distance, 10)
        self.create_subscription(Bool, '/behavior/parking_done', self.cb_parking, 10)
        # 駐車の制御器の状態。TIMEOUT なら done が来ても失敗として記録する (✎ 2026-09-30: タイムアウトで枠の外に
        # 止まっても「駐車成功 (+2 周)」と記録していた)
        self.parking_timeout = False
        self.create_subscription(String, '/behavior/parking_state', self.cb_parking_state, 10)
        self.create_subscription(Bool, '/behavior/recovery_started',
                                 self.cb_recovery, 10)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)

        # --- Publisher ---
        # レース開始時の 3 つ (計測開始 / オドメトリリセット / 駐車枠) は
        # **1 回しか送らない**。既定の VOLATILE だと、その瞬間に購読側の
        # ノードがまだ起動しきっていないと**黙って消える**。
        # 実測: レース開始が lap_counter の初期化より 0.296 秒早く、
        # enable が届かず周回計測が最後まで始まらなかった
        # (ラップタイムも予選終了判定も出ない = レースが終わらない)。
        # ノードの起動順は負荷で前後するので、待ち時間で誤魔化さず
        # latched (TRANSIENT_LOCAL) にして遅れて来た購読者にも届くようにする。
        self.pub_status = self.create_publisher(RaceStatus, '/race_status', 10)
        self.pub_lap_enable = self.create_publisher(Bool, '/lap_counter/enable',
                                                   LATCHED)
        self.pub_odom_reset = self.create_publisher(Bool, '/odom/reset', LATCHED)
        self.pub_slot = self.create_publisher(UInt8, '/parking/target_slot',
                                              LATCHED)
        self.pub_summary = self.create_publisher(String, '/race/summary', 10)

        self.create_timer(1.0 / float(p('rate_hz').value), self.update)
        self.create_timer(1.0, self.publish_summary)

        self.get_logger().info(
            f"RaceManager started: mode={p('mode').value} "
            f"start_lane={self.start_lane} (駐車枠 P{self.start_lane})"
        )

    # -----------------------------------------------------------------
    def cb_run(self, msg: Bool):
        if msg.data and not self.run_flag:
            self._start()
        elif not msg.data and self.run_flag:
            self._stop()
        self.run_flag = bool(msg.data)

    def cb_lap(self, msg: Int32):
        # 発進の直後は lap_counter がまだ前の走行の周回数を出している。0 に戻ったのを見るまで採らない
        # (2026-10-12 実機: 予選 3 周の次の発進で「予選終了 3周 0.08s」になり、車が動かなかった)
        if not getattr(self, '_lap_synced', True):
            if msg.data != 0:
                return
            self._lap_synced = True
        self.lap_count = msg.data

    def cb_progress(self, msg: Float32):
        self.lap_progress = msg.data

    def cb_lap_time(self, msg: Float32):
        self.last_lap_time = msg.data
        if self.best_lap_time <= 0.0 or msg.data < self.best_lap_time:
            self.best_lap_time = msg.data

    def cb_distance(self, msg: Float64):
        self.distance = msg.data

    def cb_parking_state(self, msg):
        if msg.data == 'TIMEOUT':
            self.parking_timeout = True

    def cb_parking(self, msg: Bool):
        if msg.data and not self.parking_completed:
            self.parking_completed = True
            self.get_logger().info("駐車チャレンジ完了")

    def cb_recovery(self, msg: Bool):
        if msg.data:
            self.recovery_count += 1

    def cb_zone(self, msg: ZoneState):
        # 矢印ゲートを抜けて狭い道を通過したらボーナス候補としてカウントする。
        # 実際の加点は審判判断だが、こちらでも記録して走行後の検証に使う。
        if (self._prev_zone == ZoneState.ZONE_ARROW_GATE
                and msg.zone == ZoneState.ZONE_NARROW):
            self.arrow_bonus += 1
        self._prev_zone = msg.zone

    # -----------------------------------------------------------------
    def _start(self):
        self.phase = RaceStatus.PHASE_RACING
        self.start_time = self.get_clock().now()
        self.parking_start_time = None
        self.lap_count = 0
        self._lap_synced = False
        self.parking_completed = False
        self.recovery_count = 0
        self.arrow_bonus = 0
        self.best_lap_time = 0.0

        self._pub_bool(self.pub_odom_reset, True)
        self._pub_bool(self.pub_lap_enable, True)

        slot = UInt8()
        slot.data = self.start_lane
        self.pub_slot.publish(slot)

        self.get_logger().info(
            f"=== レース開始 ({'予選' if self.mode == RaceStatus.MODE_QUALIFY else '決勝'}) ==="
        )

    def _stop(self):
        self.phase = RaceStatus.PHASE_IDLE
        self._pub_bool(self.pub_lap_enable, False)
        self.get_logger().info("=== 走行停止 ===")

    @staticmethod
    def _pub_bool(pub, value):
        m = Bool()
        m.data = bool(value)
        pub.publish(m)

    def _elapsed(self):
        if self.start_time is None:
            return 0.0
        return (self.get_clock().now() - self.start_time).nanoseconds * 1e-9

    # =================================================================
    def update(self):
        elapsed = self._elapsed()

        if self.phase == RaceStatus.PHASE_RACING:
            if self.mode == RaceStatus.MODE_QUALIFY:
                # 予選: 3 周でゴール
                if self.lap_count >= self.qualify_laps:
                    self.phase = RaceStatus.PHASE_FINISHED
                    # recovery_count は車載の自動復帰 (スタック脱出・衝突後退) の回数。
                    # 手動復帰 (+5s/回) は人が車を置き直した時に審判が付けるもので、
                    # 車からは分からないのでここでは加算しない。
                    self.get_logger().info(
                        f"=== 予選終了 {self.qualify_laps}周 {elapsed:.2f}s "
                        f"(自動復帰 {self.recovery_count}回、ペナルティなし) ==="
                    )
            else:
                # 決勝: 3 分経過で駐車チャレンジへ
                if elapsed >= self.final_duration:
                    if self.do_parking:
                        self.phase = RaceStatus.PHASE_PARKING
                        self.parking_start_time = self.get_clock().now()
                        self.get_logger().info(
                            f"=== 3分経過 → 駐車チャレンジ開始 "
                            f"(目標 P{self.start_lane}) ==="
                        )
                    else:
                        self.phase = RaceStatus.PHASE_FINISHED

        elif self.phase == RaceStatus.PHASE_PARKING:
            t_park = 0.0
            if self.parking_start_time is not None:
                t_park = (self.get_clock().now()
                          - self.parking_start_time).nanoseconds * 1e-9
            if self.parking_completed or t_park >= self.parking_duration:
                self.phase = RaceStatus.PHASE_FINISHED
                self.get_logger().info(
                    f"=== 決勝終了 {self.lap_count}周 "
                    f"駐車{'成功(+2周)' if self.parking_completed and not self.parking_timeout else '失敗'} "
                    f"矢印ボーナス候補 {self.arrow_bonus}回 "
                    f"自動復帰 {self.recovery_count}回 ==="
                )

        self._publish_status(elapsed)

    def _publish_status(self, elapsed):
        m = RaceStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.mode = self.mode
        m.phase = self.phase
        m.lap_count = int(self.lap_count)
        m.lap_progress = float(self.lap_progress)
        m.elapsed_s = float(elapsed)
        m.total_distance_m = float(self.distance)
        m.last_lap_time_s = float(self.last_lap_time)
        m.best_lap_time_s = float(self.best_lap_time)
        m.start_lane = int(self.start_lane)
        m.arrow_bonus_count = int(self.arrow_bonus)
        m.recovery_count = int(self.recovery_count)
        m.parking_completed = bool(self.parking_completed and not self.parking_timeout)

        if self.mode == RaceStatus.MODE_FINAL:
            if self.phase == RaceStatus.PHASE_PARKING and self.parking_start_time:
                t_park = (self.get_clock().now()
                          - self.parking_start_time).nanoseconds * 1e-9
                m.remaining_s = float(max(0.0, self.parking_duration - t_park))
            else:
                m.remaining_s = float(max(0.0, self.final_duration - elapsed))
        else:
            m.remaining_s = -1.0

        self.pub_status.publish(m)

    def publish_summary(self):
        if self.phase == RaceStatus.PHASE_IDLE:
            return
        phase_name = {RaceStatus.PHASE_RACING: 'RACING',
                      RaceStatus.PHASE_PARKING: 'PARKING',
                      RaceStatus.PHASE_FINISHED: 'FINISHED'}.get(self.phase, '?')
        s = String()
        s.data = (f"[{phase_name}] lap={self.lap_count} "
                  f"t={self._elapsed():.1f}s dist={self.distance:.1f}m "
                  f"recover={self.recovery_count}")
        self.pub_summary.publish(s)


def main(args=None):
    rclpy.init(args=args)
    node = RaceManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
