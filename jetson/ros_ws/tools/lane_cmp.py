#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
走行中の lane_detector (/lane_info_cam) を真値と突き合わせる。

真値は「先行注視点で左右の壁までの距離の差の半分」(course のレイキャスト)。
LaneInfo.cross_track_error_m と同じ「コリドー中心が車のどちら側か(+左)」。
"""
import math
import sys

sys.path.insert(0, '/home/jetson/ros_ws/src/minicar_sim/scripts')

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from minicar_msgs.msg import LaneInfo, ZoneState

from course import default_course, raycast

ZN = {0: 'UNKNOWN', 1: 'NORMAL', 2: 'TUNNEL', 3: 'SLOPE', 4: 'LIGHT', 5: 'MU',
      6: 'NARROW', 7: 'ARROW', 8: 'ROUGH', 9: 'PARKING'}


class LaneCmp(Node):

    def __init__(self):
        super().__init__('lane_cmp')
        self.course = default_course(True)
        self.segs = self.course.wall_segments()
        self.x = self.y = self.yaw = 0.0
        self.zone = 1
        self.rows = []
        self.create_subscription(Odometry, '/odom', self.cb_odom, 10)
        self.create_subscription(LaneInfo, '/lane_info_cam', self.cb_cam, 10)
        self.create_subscription(ZoneState, '/zone_state', self.cb_zone, 10)
        self.create_timer(5.0, self.report)
        self.get_logger().info('lane_cmp up')

    def cb_odom(self, m):
        self.x = m.pose.pose.position.x
        self.y = m.pose.pose.position.y
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def cb_zone(self, m):
        self.zone = m.zone

    def truth(self, la):
        px = self.x + la * math.cos(self.yaw)
        py = self.y + la * math.sin(self.yaw)
        dl = raycast(self.segs, px, py, self.yaw + math.pi / 2, 5.0)
        dr = raycast(self.segs, px, py, self.yaw - math.pi / 2, 5.0)
        return (dl - dr) / 2.0, dl + dr

    def cb_cam(self, m):
        la = m.lookahead_m if m.lookahead_m > 0.05 else 0.55
        t_cte, t_w = self.truth(la)
        self.rows.append((self.zone, bool(m.valid), m.cross_track_error_m,
                          t_cte, m.corridor_width_m, t_w, m.confidence))

    def report(self):
        if not self.rows:
            return
        rows, self.rows = self.rows, []
        by_zone = {}
        for z, valid, cte, t_cte, w, t_w, conf in rows:
            by_zone.setdefault(z, []).append((valid, cte, t_cte, w, t_w, conf))
        out = []
        for z, v in sorted(by_zone.items()):
            n = len(v)
            nv = sum(1 for r in v if r[0])
            if nv:
                e = np.array([abs(r[1] - r[2]) for r in v if r[0]])
                we = np.array([r[3] - r[4] for r in v if r[0]])
                out.append(f'{ZN.get(z, z)}: n={n} valid={nv}/{n} '
                           f'|cte誤差|平均={e.mean():.3f} 最大={e.max():.3f} '
                           f'幅差平均={we.mean():+.2f}')
            else:
                out.append(f'{ZN.get(z, z)}: n={n} valid=0/{n} (検出なし)')
        self.get_logger().info(' | '.join(out))


def main():
    rclpy.init()
    node = LaneCmp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
