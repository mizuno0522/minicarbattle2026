#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sim の地上真値 /odom を CSV に記録する (どこで時間を失っているかの分析用)。

  python3 tools/sweep/speed_trace.py OUT.csv   (SIGINT/SIGTERM で閉じる)
列: sim_t, x, y, yaw, v, mu, cmd_v (/drive_cmd の目標速度), src, arb_v (/arbiter/speed_target), thr (/actuator_cmd), slip (/sim/wheel_slip), fa (free_ahead_m), hl (data_health), vt0/vtmin/vfree/f/vlead/vsol (/mppi/diag の速度の内訳), fx/fy/fyaw (/fusion/odom の推定位置)
"""
import math
import signal
import sys

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Float32MultiArray
from minicar_msgs.msg import DriveCommand, FusionState


class Rec(Node):
    def __init__(self, path):
        super().__init__('speed_trace')
        self.f = open(path, 'w')
        self.f.write('sim_t,x,y,yaw,v,mu,cmd_v,src,arb_v,thr,slip,fa,hl,vt0,vtmin,vfree,f,vlead,vsol,fx,fy,fyaw\n')
        self.t = None
        self.mu = float('nan')
        self.cmd_v = float('nan')
        self.src = ''
        self.arb_v = self.thr = self.slip = self.fa = self.hl = float('nan')
        self.vd = [float('nan')] * 6
        self.fp = [float('nan')] * 3
        self.create_subscription(Float32, '/sim/time', lambda m: setattr(self, 't', m.data), 20)
        self.create_subscription(Float32, '/sim/mu', lambda m: setattr(self, 'mu', m.data), 20)
        self.create_subscription(Odometry, '/sim/odom_truth', self.cb, 50)
        self.create_subscription(Odometry, '/fusion/odom', self.cb_fodom, 20)
        self.create_subscription(DriveCommand, '/drive_cmd', self.cb_cmd, 20)
        self.create_subscription(Float32, '/arbiter/speed_target', lambda m: setattr(self, 'arb_v', m.data), 20)
        self.create_subscription(FusionState, '/fusion/state', self.cb_fus, 20)
        self.create_subscription(Float32MultiArray, '/mppi/diag', self.cb_diag, 20)
        self.create_subscription(Float32, '/sim/wheel_slip', lambda m: setattr(self, 'slip', m.data), 20)
        self.create_subscription(DriveCommand, '/actuator_cmd', lambda m: setattr(self, 'thr', m.throttle_norm), 20)

    def cb_fodom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.fp = [m.pose.pose.position.x, m.pose.pose.position.y, yaw]

    def cb_diag(self, m):
        if len(m.data) >= 16:
            self.vd = list(m.data[10:16])

    def cb_fus(self, m):
        self.fa = m.free_ahead_m
        self.hl = m.data_health

    def cb_cmd(self, m):
        self.cmd_v = m.speed_mps
        self.src = m.source

    def cb(self, m):
        if self.t is None:
            return
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = m.pose.pose.position
        self.f.write(f'{self.t:.3f},{p.x:.4f},{p.y:.4f},{yaw:.4f},{m.twist.twist.linear.x:.3f},{self.mu:.2f},{self.cmd_v:.3f},{self.src},{self.arb_v:.3f},{self.thr:.3f},{self.slip:.3f},{self.fa:.2f},{self.hl:.2f},' + ','.join(f'{x:.2f}' for x in self.vd) + ',' + ','.join(f'{x:.3f}' for x in self.fp) + '\n')


def main():
    rclpy.init()
    n = Rec(sys.argv[1])
    stop = lambda *_: (n.f.close(), sys.exit(0))   # noqa: E731
    signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if not n.f.closed:
            n.f.close()


if __name__ == '__main__':
    main()
