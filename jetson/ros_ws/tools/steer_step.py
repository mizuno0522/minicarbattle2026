#!/usr/bin/env python3
"""サーボを指定のパルス幅へ順に動かして保持する (車体を浮かせて限界を見る用)。

usage: steer_step.py <us>:<sec> [<us>:<sec> ...]   スロットルは常に中立。最後は中立へ戻す。
hw_params.yaml の steer_left_us=1900 / steer_right_us=1100 / center=1500 を前提に換算する。
"""
import sys
import time

import rclpy
from minicar_msgs.msg import DriveCommand

rclpy.init()
n = rclpy.create_node('steer_step')
pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10)


def hold(us, sec):
    t = time.monotonic()
    while time.monotonic() - t < sec:
        m = DriveCommand()
        m.source = 'steer_step'
        m.use_raw_throttle = True
        m.throttle_norm = 0.0
        m.steer_norm = max(-1.0, min(1.0, (us - 1500) / 400.0))
        pub.publish(m)
        rclpy.spin_once(n, timeout_sec=0.03)


cur = 1500
for a in sys.argv[1:]:
    us, sec = a.split(':')
    us, sec = int(us), float(sec)
    # 0.5 秒かけてゆっくり移す
    for k in range(1, 11):
        hold(cur + (us - cur) * k / 10.0, 0.05)
    print(f'{us}us を {sec:.0f} 秒', flush=True)
    hold(us, sec)
    cur = us
for k in range(1, 11):
    hold(cur + (1500 - cur) * k / 10.0, 0.05)
hold(1500, 0.5)
m = DriveCommand()
m.source = 'steer_step'
m.disarm = True
pub.publish(m)
rclpy.spin_once(n, timeout_sec=0.2)
print('中立へ戻した')
