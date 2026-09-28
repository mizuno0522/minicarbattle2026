#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
幅ゲート (判断層・決勝のみ)。

前の車の横を通るのに要る幅と、実際に空いている幅を比べ、足りなければ
着手しない。結果は MPPI へ「横方向の目標オフセット 1 本」(/overtake/offset)
として渡る。判断層は「行くな」しか言えない ── 判断層が「行け」と言っても
MPPI が安全コスト (壁 0.123 m 下限・他車カプセル) で寄らなければ通らない。
この分離が無いと、追い越しが通らなかったとき「判断が悪いのか、コストが
重いのか」が切り分けられない (二層の権限分離)。

必要な片側の空き (M6 から):
  実効安全距離 0.365 (中心間) + 壁下限 0.123 − 自車が使う分は
  OpponentInfo.gap_* が「他車の端から壁まで」の空きなので、
  required = d_safe + wall_floor + (gap の測り方の補正)。

陽性対照 (SS9): 着手した回数・見送った回数を /overtake/gate_state で数える。
着手 0 なら「幅ゲートが厳しすぎる」か「他車が来ていない」を疑う。
"""

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node

from std_msgs.msg import Float32, Float32MultiArray

from minicar_msgs.msg import OpponentInfo, RaceStatus


class OvertakeGate(Node):

    def __init__(self):
        super().__init__('overtake_gate')

        d = self.declare_parameter
        d('rate_hz', 15.0)
        d('engage_distance_m', 1.5)    # これより近い他車で判断を始める
        d('release_distance_m', 0.8)   # 後方これ以上で解除 (前方距離で近似)
        d('required_gap_m', 0.39)      # 片側の必要な空き (0.365+0.123−0.1 補正)
        d('pass_offset_m', 0.32)       # 他車の端からさらに寄せる量
        d('max_offset_m', 0.40)        # コリドー拡張の上限
        d('commit_ticks', 4)           # 連続成立でコミット (ちらつき防止)
        d('release_ticks', 6)
        d('opponent_timeout_s', 0.5)
        d('final_only', True)          # 決勝 (MODE_FINAL) でのみ着手する

        g = lambda n: self.get_parameter(n).value
        self.rate = float(g('rate_hz'))
        self.engage = float(g('engage_distance_m'))
        self.required = float(g('required_gap_m'))
        self.pass_off = float(g('pass_offset_m'))
        self.max_off = float(g('max_offset_m'))
        self.commit_ticks = int(g('commit_ticks'))
        self.release_ticks = int(g('release_ticks'))
        self.timeout = float(g('opponent_timeout_s'))
        self.final_only = bool(g('final_only'))

        self.opp = None
        self.t_opp = 0.0
        self.race = None
        self.side = 0            # -1 右 / 0 なし / +1 左
        self.ok_count = 0
        self.ng_count = 0
        self.n_commit = 0        # 陽性対照: 着手回数
        self.n_decline = 0       # 陽性対照: 見送り回数

        self.create_subscription(OpponentInfo, '/opponent_info',
                                 self.cb_opp, 10)
        self.create_subscription(RaceStatus, '/race_status', self.cb_race, 10)
        self.pub_offset = self.create_publisher(Float32, '/overtake/offset', 10)
        self.pub_state = self.create_publisher(Float32MultiArray,
                                               '/overtake/gate_state', 10)
        self.create_timer(1.0 / self.rate, self.update)
        self.get_logger().info("OvertakeGate started (required gap "
                               f"{self.required:.3f} m)")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_opp(self, msg: OpponentInfo):
        self.opp = msg
        self.t_opp = self._now()

    def cb_race(self, msg: RaceStatus):
        self.race = msg

    # -----------------------------------------------------------------
    def update(self):
        offset = 0.0
        opp = self.opp
        fresh = opp is not None and (self._now() - self.t_opp) < self.timeout
        is_final = (self.race is not None
                    and self.race.mode == RaceStatus.MODE_FINAL)
        engaged = (fresh and (is_final or not self.final_only)
                   and opp.stable_detected
                   and opp.distance_m <= self.engage)

        if engaged:
            left_ok = opp.gap_left_m >= self.required
            right_ok = opp.gap_right_m >= self.required
            want = 0
            if left_ok or right_ok:
                want = 1 if (opp.gap_left_m >= opp.gap_right_m and left_ok) \
                    else (-1 if right_ok else 1)
            if want != 0 and (self.side == want or self.side == 0):
                self.ok_count += 1
                self.ng_count = 0
                if self.side == 0 and self.ok_count >= self.commit_ticks:
                    self.side = want
                    self.n_commit += 1
                    self.get_logger().info(
                        f"幅ゲート通過 → {'左' if want > 0 else '右'}へ "
                        f"(gap L/R = {opp.gap_left_m:.2f}/"
                        f"{opp.gap_right_m:.2f})")
            else:
                self.ng_count += 1
                self.ok_count = 0
                if self.side == 0 and self.ng_count == self.commit_ticks:
                    self.n_decline += 1     # 幅が足りず見送り
                if self.side != 0 and self.ng_count >= self.release_ticks:
                    self.side = 0
        else:
            self.ng_count += 1
            self.ok_count = 0
            if self.side != 0 and self.ng_count >= self.release_ticks:
                self.side = 0

        if self.side != 0 and fresh:
            # 他車の中心位置 (横) から安全距離ぶん外へ。上限つき。
            target = opp.lateral_offset_m + self.side * self.pass_off
            # 寄せる向きと side が食い違う場合は side の向きを優先する
            offset = max(-self.max_off, min(self.max_off, target))
            if offset * self.side < 0:
                offset = self.side * self.pass_off

        m = Float32()
        m.data = float(offset)
        self.pub_offset.publish(m)
        st = Float32MultiArray()
        st.data = [float(self.side), float(self.n_commit),
                   float(self.n_decline),
                   float(opp.gap_left_m if fresh else -1.0),
                   float(opp.gap_right_m if fresh else -1.0)]
        self.pub_state.publish(st)


def main(args=None):
    rclpy.init(args=args)
    node = OvertakeGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
