#!/usr/bin/env python3
"""ESC のハイポイント設定用: esc_val ファイルの値 (生のスロットル -1〜+1) を出し続ける。舵は中立。
ファイルが消えたら中立を出して終わる。車輪は浮かせておく。"""
import os, time, rclpy
from minicar_msgs.msg import DriveCommand
F = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'esc_val')
rclpy.init(); n = rclpy.create_node('esc_hold'); pub = n.create_publisher(DriveCommand, '/actuator_cmd', 10)
def send(v):
    m = DriveCommand(); m.source = 'esc_hold'; m.use_raw_throttle = True; m.throttle_norm = float(v); pub.publish(m)
last = None
try:
    while os.path.exists(F):
        try: v = max(-1.0, min(1.0, float(open(F).read().strip() or 0)))
        except ValueError: v = 0.0
        if v != last: print(f'出力 {v:+.2f}', flush=True); last = v
        send(v); rclpy.spin_once(n, timeout_sec=0.03)
finally:
    for _ in range(20): send(0.0); rclpy.spin_once(n, timeout_sec=0.03)
