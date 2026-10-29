#!/usr/bin/env python3
"""録画の再生用: /actuator_cmd からブリッジと同じ式で車輪の距離を作り直して /sensors/wheel_distance へ出す。
usage: wheel_model_node.py <lag|esc> [スロットル上限 0.38]   (use_sim_time。replay_fusion2.sh から使う)"""
import sys, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand
from minicar_common.wheel_speed_model import ThrottleSpeedModel
kind = sys.argv[1]; cap = float(sys.argv[2]) if len(sys.argv) > 2 else 0.38
rclpy.init(); n = Node('wheel_model', parameter_overrides=[Parameter('use_sim_time', value=True)])
import os
M = ThrottleSpeedModel(kind, gain=float(os.environ.get("WGAIN", 10.0)), offset=float(os.environ.get("WOFF", 0.075)), v_max=3.05, brake_gain=3.5, brake_decel=2.0, reverse_wait_s=1.3)   # hw_params.yaml と同じ
pub = n.create_publisher(Float32, '/sensors/wheel_distance', 10); st = {'thr': 0.0, 'steer': 0.0, 't': None, 'tc': -1e9}
def cb(m):
    st['thr'] = 0.0 if m.brake else min(cap, max(-1.0, m.throttle_norm)); st['steer'] = max(-0.75, min(0.75, m.steer_norm)); st['tc'] = n.get_clock().now().nanoseconds * 1e-9
def tick():
    t = n.get_clock().now().nanoseconds * 1e-9
    if st['t'] is None or t <= st['t']: st['t'] = t; return
    dt = min(0.2, t - st['t']); st['t'] = t
    thr = st['thr'] if t - st['tc'] < 0.25 else 0.0
    pub.publish(Float32(data=float(M.step(thr, st['steer'], dt) * dt)))
n.create_subscription(DriveCommand, '/actuator_cmd', cb, 10); n.create_timer(0.05, tick)
rclpy.spin(n)
