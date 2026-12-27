"""lean_spin の動作: 購読・タイマー・サービス (パラメータ)・途中の増減・止め方。  python3 test_lean_spin.py"""
import os, signal, subprocess, sys, time
CHILD = r'''
import sys, time, rclpy
import minicar_common.rclpy_lean
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Int32
class N(Node):
    def __init__(self):
        super().__init__('lean_t'); self.declare_parameter('a', 1)
        self.p=self.create_publisher(Int32,'lean_x',50); self.got=[]; self.late=[]; self.k=0; self.once=0
        self.s=self.create_subscription(Int32,'lean_x',lambda m:self.got.append(m.data),50)
        self.t=self.create_timer(0.01,self.tick); self.o=self.create_timer(0.05,self.one)
    def one(self): self.once+=1; self.destroy_timer(self.o)
    def tick(self):
        self.k+=1
        if self.k<=100: self.p.publish(Int32(data=self.k))
        if self.k==50: self.s2=self.create_subscription(Int32,'lean_x',lambda m:self.late.append(m.data),50)
        if self.k==150: self.destroy_subscription(self.s2)
rclpy.init(); n=N(); print('up',flush=True); how='?'
try: rclpy.spin(n); how='return'
except KeyboardInterrupt: how='kbd'
except ExternalShutdownException: how='ext'
print(n.got==list(range(1,101)), len(n.late), n.once, n.k, n.get_parameter('a').value, how, flush=True)
'''
def run(sig, env):
    p = subprocess.Popen([sys.executable, '-c', CHILD], stdout=subprocess.PIPE, text=True, env={**os.environ, **env})
    p.stdout.readline(); time.sleep(1.5)
    r = subprocess.run(['ros2', 'param', 'set', '/lean_t', 'a', '7'], capture_output=True, text=True, timeout=30)
    p.send_signal(sig); out = p.communicate(timeout=10)[0].split(); print(env, sig.name, out, r.stdout.strip()); return out
bad = 0
for sg in (signal.SIGINT, signal.SIGTERM):
    a, b = run(sg, {'MINICAR_LEAN_SPIN': '1'}), run(sg, {'MINICAR_LEAN_SPIN': '0'})
    ok = a[0] == 'True' and 40 <= int(a[1]) <= 52 and a[2] == '1' and a[4] == '7' and a[5] == b[5]
    bad += not ok
print('OK' if not bad else 'NG'); sys.exit(bad)
