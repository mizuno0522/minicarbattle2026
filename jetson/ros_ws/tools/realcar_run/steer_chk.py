#!/usr/bin/env python3
"""舵だけを 中立 → 左半分 → 左いっぱい → 中立 → 右半分 → 右いっぱい → 中立 と動かす (スロットルは 0)。
走行スタックが動いているときは cmd_arbiter を一時停止 (SIGSTOP) してから使う。"""
import time, rclpy
from minicar_msgs.msg import DriveCommand, VehicleStatus
SEQ = [(0.0, 1.5), (0.5, 2.0), (1.0, 2.0), (0.0, 2.0), (-0.5, 2.0), (-1.0, 2.0), (0.0, 2.0)]
rclpy.init(); n = rclpy.create_node('steer_chk'); pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10); last = {}
n.create_subscription(VehicleStatus, '/vehicle_status', lambda m: last.update(m=m), 10)
def send(s):
    m = DriveCommand(); m.source = 'steer_chk'; m.use_raw_throttle = True; m.throttle_norm = 0.0; m.steer_norm = float(s); pub.publish(m)
try:
    for s, sec in SEQ:
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec: send(s); rclpy.spin_once(n, timeout_sec=0.03)
        print(f'舵 {s:+.1f} を {sec:.1f} 秒  armed={getattr(last.get("m"), "armed", None)}', flush=True)
finally:
    for _ in range(15): send(0.0); rclpy.spin_once(n, timeout_sec=0.03)
