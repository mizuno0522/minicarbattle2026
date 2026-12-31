#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cmd_arbiter の前方の上限に、走る線に沿った空き (/mppi/line_ahead) を使うときの試験。rclpy が要る。"""
import time

import rclpy
from std_msgs.msg import Float32

from cmd_arbiter import CmdArbiter


def main():
    rclpy.init()
    n = CmdArbiter()
    n.front_arc, n.front_limit_on = True, True
    n.lidar_front, n.t_lidar = 0.8, time.monotonic()
    slow = n._apply_front_limit(3.0, 'mppi')
    n.cb_line_ahead(Float32(data=4.1))
    fast = n._apply_front_limit(3.0, 'mppi')
    n.line_ahead = (4.1, time.monotonic() - 0.3)       # 届かなくなったら、弧の見方に戻る
    n.t_lidar = time.monotonic()
    stale = n._apply_front_limit(3.0, 'mppi')
    ok = slow < 2.0 and fast > 2.9 and abs(stale - slow) < 0.05
    print(f"{'OK' if ok else 'NG'}  弧だけ {slow:.2f} / 線の空きあり {fast:.2f} / 途絶えた後 {stale:.2f} m/s")
    n.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
