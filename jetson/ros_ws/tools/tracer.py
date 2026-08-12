#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
検証用トレーサ。ROS の外から自車の走りを観測する。

出力: 0.2s ごとに
  t, prog(周回進捗%), lap, off_center(中心線からの横ズレ, +左/-右=外壁側),
  clr(最寄り壁までの距離), v, zone, src(選択中コントローラ)
デッドロック(v≈0が続く)とトンネル区間を強調表示する。

course.py を import するため minicar_sim の share/src を sys.path に足す。
"""
import math
import sys
import os

from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Float32
from minicar_msgs.msg import ZoneState, LaneInfo

# course.py は minicar_sim/scripts にある
WS = '/home/jetson/ros_ws'
sys.path.insert(0, os.path.join(WS, 'src/minicar_sim/scripts'))
from course import default_course  # noqa: E402

ZN = {0: 'UNK', 1: 'NORMAL', 2: 'TUNNEL', 3: 'SLOPE', 4: 'LIGHT',
      5: 'MU', 6: 'NARROW', 7: 'ARROW', 8: 'ROUGH', 9: 'PARK'}


class Tracer(Node):
    def __init__(self):
        super().__init__('tracer')
        use_shortcut = os.environ.get('USE_SHORTCUT', '1') != '0'
        self.course = default_course(use_shortcut=use_shortcut)
        self.total = self.course.total_length
        self.x = self.y = 0.0
        self.v = 0.0
        self.src = '?'
        self.zone = 1
        self.prev_prog = None
        self.lap = 0
        self.t0 = None
        self.low_v_since = None
        self.max_off_tunnel = 0.0
        self.deadlock_reported = False

        self.he = 0.0        # heading error
        self.cte = 0.0       # cross-track error
        self.steer = 0.0     # commanded steer (rad)
        self.lane_valid = False

        self.create_subscription(Odometry, '/odom', self.cb_odom, 20)
        self.create_subscription(String, '/arbiter/selected_source', self.cb_src, 10)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)
        self.create_subscription(LaneInfo, '/lane_info', self.cb_lane, 10)
        self.create_subscription(Float32, '/control/steer_rad', self.cb_steer, 10)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(f'tracer up. total_len={self.total:.2f} shortcut={use_shortcut}')

    def cb_odom(self, m):
        self.x = m.pose.pose.position.x
        self.y = m.pose.pose.position.y
        self.v = m.twist.twist.linear.x

    def cb_src(self, m):
        self.src = m.data

    def cb_zone(self, m):
        self.zone = m.zone

    def cb_lane(self, m):
        self.he = m.heading_error_rad
        self.cte = m.cross_track_error_m
        self.lane_valid = m.valid

    def cb_steer(self, m):
        self.steer = m.data

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        t = now - self.t0

        s, d, _ = self.course.nearest(self.x, self.y)
        prog = s / self.total
        off = d  # +左 / -右(外壁側)
        clr = self.course.clearance(self.x, self.y)

        # ラップ跨ぎ検出 (progが 1→0 に落ちたら +1)。
        # スタート地点は prog≒1.0/0.0 の境界にあり発進直後に誤検出するので、
        # 一度コース中盤 (prog 0.4-0.6) を通過して以降のみカウントする。
        if 0.4 < prog < 0.6:
            self.mid_seen = True
        if (self.prev_prog is not None and self.prev_prog > 0.8 and prog < 0.2
                and getattr(self, 'mid_seen', False)):
            self.lap += 1
            self.mid_seen = False
            self.get_logger().warn(f'*** LAP {self.lap} completed @ t={t:.1f}s ***')
        self.prev_prog = prog

        in_tunnel = self.zone == 2
        if in_tunnel:
            self.max_off_tunnel = max(self.max_off_tunnel, abs(off))

        # デッドロック検出: 動いていて然るべきなのに v≈0 が 1.5s 継続。
        # 発進前 (t<5s / コントローラ未選択) は除外する。
        if t < 5.0 or self.src in ('?', 'behavior'):
            self.low_v_since = None
        elif abs(self.v) < 0.05:
            if self.low_v_since is None:
                self.low_v_since = t
            elif t - self.low_v_since > 1.5 and not self.deadlock_reported:
                self.get_logger().error(
                    f'!!! DEADLOCK v~0 for {t - self.low_v_since:.1f}s '
                    f'prog={prog*100:.1f}% off={off:+.2f} clr={clr:.2f} '
                    f'zone={ZN.get(self.zone)} src={self.src}')
                self.deadlock_reported = True
        else:
            self.low_v_since = None
            self.deadlock_reported = False

        flag = ''
        if in_tunnel:
            flag = ' <TUNNEL>'
        if clr < 0.06:
            flag += ' <WALL!>'
        self.get_logger().info(
            f't={t:5.1f} prog={prog*100:5.1f}% lap={self.lap} '
            f'off={off:+.2f} clr={clr:.2f} v={self.v:+.2f} '
            f'zone={ZN.get(self.zone,"?"):6s} src={self.src:12s} '
            f'he={self.he:+.2f} cte={self.cte:+.2f} str={self.steer:+.2f}{flag}')


def main():
    rclpy.init()
    n = Tracer()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
