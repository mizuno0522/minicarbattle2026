#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RViz2 に走行状況を文字で出す HUD。

チューニング中はシムが試行ごとに落ちて上がるので、このノードは
シムとは独立に動かしておく (RViz と同じ扱い)。トピックが一時的に
途切れても、最後に見えた値を薄く表示し続ける。

  python3 hud.py

出力: /hud/markers (visualization_msgs/MarkerArray, odom フレーム)
"""

import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from std_msgs.msg import String, ColorRGBA, Float32
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

from minicar_msgs.msg import ZoneState, FusionState, PlanStatus

STATUS_FILE = '/home/jetson/ros_ws/scratchpad/tune/status.txt'

ZONE = {0: 'UNKNOWN', 1: '通常路', 2: '①トンネル', 3: '②坂道', 4: '③ライト',
        5: '④低/高μ', 6: '⑤狭い道', 7: '⑥矢印ゲート', 8: '⑦でこぼこ',
        9: '⑧駐車'}


class Hud(Node):

    def __init__(self):
        super().__init__('hud')
        self.state = '-'
        self.zone = 0
        self.fusion = None
        self.plan = None
        self.route = None
        self.speed = 0.0
        self.t_last = 0.0
        self.mu = None
        self.sideslip = 0.0
        self.wheel_slip = 0.0

        qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=5)
        self.create_subscription(String, '/behavior/state', self.cb_state, qos)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, qos)
        self.create_subscription(FusionState, '/fusion/state', self.cb_fusion, qos)
        self.create_subscription(PlanStatus, '/plan/status', self.cb_plan, qos)
        self.create_subscription(PlanStatus, '/route/status', self.cb_route, qos)
        self.create_subscription(Odometry, '/odom', self.cb_odom, 20)
        # シムの真値 (路面の摩擦モデルが効いているかを目で見るため)
        self.create_subscription(Float32, '/sim/mu', self.cb_mu, 10)
        self.create_subscription(Float32, '/sim/sideslip', self.cb_slide, 10)
        self.create_subscription(Float32, '/sim/wheel_slip', self.cb_wslip, 10)

        self.pub = self.create_publisher(MarkerArray, '/hud/markers', 1)
        self.create_timer(0.5, self.tick)
        self.get_logger().info('HUD started → /hud/markers')

    def cb_state(self, m):
        self.state = m.data or '-'
        self.t_last = time.monotonic()

    def cb_zone(self, m):
        self.zone = m.zone

    def cb_fusion(self, m):
        self.fusion = m

    def cb_plan(self, m):
        self.plan = m

    def cb_route(self, m):
        self.route = m

    def cb_mu(self, m):
        self.mu = m.data

    def cb_slide(self, m):
        self.sideslip = m.data

    def cb_wslip(self, m):
        self.wheel_slip = m.data

    def cb_odom(self, m):
        self.speed = m.twist.twist.linear.x
        self.t_last = time.monotonic()

    # -----------------------------------------------------------------
    def _rows(self):
        """(項目, 値) の並び。RViz の文字は等幅でないので、列を別マーカーに
        分けて表にする (空白で桁を揃えても崩れるため)。"""
        live = (time.monotonic() - self.t_last) < 2.0
        rows = [('状態', '走行中' if live else '停止中 (試行の切替待ち)')]
        try:
            if os.path.exists(STATUS_FILE):
                rows.append(('自動チューニング', open(STATUS_FILE).read().strip()))
        except OSError:
            pass
        rows.append(('区間 / 行動',
                     f'{ZONE.get(self.zone, self.zone)} / {self.state}'))
        rows.append(('速度', f'{self.speed:+.2f} m/s'))
        if self.mu is not None:
            # 路面の摩擦とその上での限界。最小旋回半径 0.58m での限界速度
            v_lim = math.sqrt(max(0.0, self.mu * 9.81 * 0.58))
            rows.append(('路面の摩擦μ',
                         f'{self.mu:.2f}  (最小半径での限界 {v_lim:.2f} m/s)'))
            rows.append(('横滑り / 空転',
                         f'{self.sideslip:+.2f} m/s / {100*self.wheel_slip:.0f} %'))
        f = self.fusion
        if f is not None:
            src = [n for n, ok in (('LiDAR', f.ok_lidar), ('ToF', f.ok_tof),
                                   ('超音波', f.ok_sonar), ('カメラ', f.ok_camera),
                                   ('地磁気', f.ok_mag)) if ok]
            rows.append(('融合センサ', '+'.join(src) if src else 'なし'))
            rows.append(('データ鮮度', f'{f.data_health:.2f}'))
            rows.append(('前方の空き', f'{f.free_ahead_m:.2f} m'))
            rows.append(('ヨー角の不確かさ',
                         f'{math.degrees(f.yaw_sigma_rad):.1f}°'))
        r = self.route
        if r is not None:
            rows.append(('参照ライン',
                         ('有効' if r.valid else '無効')
                         + ('  ★逆走' if r.blocked else '')))
            rows.append(('参照からの横ズレ', f'{r.lateral_offset_m:+.3f} m'))
            rows.append(('周回進捗', f'{100.0 * r.cost:.0f} %'))
        p_ = self.plan
        if p_ is not None:
            rows.append(('経路計画',
                         ('有効' if p_.valid else '無効')
                         + ('  ★塞がれている' if p_.blocked else '')))
            rows.append(('目標速度', f'{p_.target_speed_mps:.2f} m/s'))
            rows.append(('経路の余裕', f'{p_.clearance_m:.2f} m'))
            rows.append(('通れる候補',
                         f'{p_.n_feasible} / {p_.n_candidates}'))
        return rows

    def _text(self, mid, x, y, text, size, color):
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'hud'
        m.id = mid
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position = Point(x=float(x), y=float(y), z=0.0)
        m.pose.orientation.w = 1.0
        m.scale.z = float(size)
        m.color = color
        m.text = text
        return m

    def tick(self):
        live = (time.monotonic() - self.t_last) < 2.0
        a = 1.0 if live else 0.45
        head = ColorRGBA(r=1.0, g=0.72, b=0.35, a=a)
        key = ColorRGBA(r=0.72, g=0.78, b=0.86, a=a)
        val = ColorRGBA(r=1.0, g=0.97, b=0.90, a=a)

        rows = self._rows()
        arr = MarkerArray()
        y_top = 7.75
        dy = 0.24
        arr.markers.append(self._text(0, 0.20, y_top + 0.34,
                                      '走行状況', 0.30, head))
        # 左列 = 項目、右列 = 値。列ごとに 1 マーカーにすると縦位置が揃う。
        arr.markers.append(self._text(
            1, 0.20, y_top, '\n'.join(k for k, _ in rows), 0.20, key))
        arr.markers.append(self._text(
            2, 2.30, y_top, '\n'.join(v for _, v in rows), 0.20, val))
        self.pub.publish(arr)


def main():
    rclpy.init()
    n = Hud()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
