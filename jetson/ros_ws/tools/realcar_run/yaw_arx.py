#!/usr/bin/env python3
"""舵指令 → ヨーレートの応答を ARX で当てる (実機の npz / sim の bag)。入力 u = v · κ(舵指令) (曲率の表)、出力 wz。
2 次 + むだ時間 d を掃引し、残差最小の d と極 (固有振動数・減衰比) を出す。v > 1.2 の区間だけ。"""
import sys, glob, math, sqlite3, numpy as np
CMD = np.array([-0.75, -0.65, -0.55, -0.45, -0.35, -0.25, -0.15, -0.05, 0.05, 0.15, 0.25, 0.35, 0.45, 0.55, 0.65, 0.75])
KAP = np.array([-1.18, -1.11, -1.05, -0.97, -0.77, -0.58, -0.37, -0.18, -0.02, 0.13, 0.34, 0.55, 0.76, 0.88, 0.99, 1.27])
DT = 0.02


def load(p):
    if p.endswith('.npz'):
        d = np.load(p); return d['t'], d['v'], d['wz'], d['steer']
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from minicar_msgs.msg import DriveCommand
    from std_msgs.msg import Float32
    db = sqlite3.connect(glob.glob(p + '/*.db3')[0]); tp = {n: i for i, n in db.execute('select id,name from topics')}
    q = lambda n: db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tp[n],))
    o = np.array([(t / 1e9, m.twist.twist.linear.x, m.twist.twist.angular.z) for t, m in ((t, deserialize_message(d, Odometry)) for t, d in q('/sim/odom_truth'))])
    a = np.array([(t / 1e9, deserialize_message(d, DriveCommand).steer_norm) for t, d in q('/actuator_cmd')])
    return o[:, 0], o[:, 1], o[:, 2], np.interp(o[:, 0], a[:, 0], a[:, 1])


for p in sys.argv[1:]:
    t, v, wz, st = load(p)
    tg = np.arange(t[0], t[-1], DT)
    v, wz, st = (np.interp(tg, t, z) for z in (v, wz, st))
    u = v * np.interp(st, CMD, KAP)
    best = None
    for d in range(0, 16):
        k = np.arange(2 + d, len(tg))
        m = (v[k] > 1.2) & (v[k - 2 - d] > 1.2)
        k = k[m]
        A = np.c_[wz[k - 1], wz[k - 2], u[k - d], u[k - d - 1]]
        c, *_ = np.linalg.lstsq(A, wz[k], rcond=None)
        r = np.sqrt(np.mean((A @ c - wz[k]) ** 2))
        if best is None or r < best[0]:
            best = (r, d, c)
    r, d, c = best
    z = np.roots([1, -c[0], -c[1]]).astype(complex)
    s = np.log(z) / DT
    wn = np.abs(s); zeta = -s.real / np.maximum(wn, 1e-9)
    gain = (c[2] + c[3]) / (1 - c[0] - c[1])
    print(f'{p.split("/")[-1][:24]:24s} むだ時間 {d * DT:.2f} s  極 ' + ', '.join(f'ωn {w / 2 / math.pi:.2f} Hz ζ {zz:.2f}' for w, zz in zip(wn, zeta)) + f'  定常ゲイン {gain:.2f}  残差 {r:.3f}')
