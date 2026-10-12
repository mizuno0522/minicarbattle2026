#!/usr/bin/env python3
"""ESC を回しながらステアを左右いっぱいへ (車輪を浮かせて)。最後は中立・停止。"""
import time
import rclpy
from minicar_msgs.msg import DriveCommand, VehicleStatus

THR = 0.12
SEQ = [(0.0, 0.0, 1.0), (0.0, THR, 2.0), (1.0, THR, 3.0), (-1.0, THR, 3.0),
       (1.0, THR, 2.0), (-1.0, THR, 2.0), (0.0, THR, 1.0), (0.0, 0.0, 1.5)]
rclpy.init()
n = rclpy.create_node('esc_steer')
pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10)
last = {}
n.create_subscription(VehicleStatus, '/vehicle_status', lambda m: last.update(m=m), 10)
try:
    for steer, thr, sec in SEQ:
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            m = DriveCommand()
            m.source = 'esc_steer'
            m.use_raw_throttle = True
            m.throttle_norm = thr
            m.steer_norm = steer
            pub.publish(m)
            rclpy.spin_once(n, timeout_sec=0.03)
        s = last.get('m')
        print(f'steer {steer:+.1f} thr {thr:.2f} {sec:.1f}s  armed={getattr(s, "armed", None)} '
              f'failsafe={getattr(s, "failsafe", None)} wheel={getattr(s, "wheel_speed_mps", float("nan")):.2f}', flush=True)
finally:
    for _ in range(20):
        m = DriveCommand()
        m.source = 'esc_steer'
        m.use_raw_throttle = True
        pub.publish(m)
        rclpy.spin_once(n, timeout_sec=0.03)
