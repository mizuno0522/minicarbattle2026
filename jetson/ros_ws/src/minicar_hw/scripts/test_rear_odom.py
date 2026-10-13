#!/usr/bin/env python3
"""rear_odom.py の試験 (ROS 不要): python3 test_rear_odom.py

FW (rear_odom.h) と同じ形のフレームを、真の速度から作って流し込み、距離・速度・ヨーレート・
停止・後退・片側のセンサ不良を確かめる。磁石 12 個 × 素子 2 個 = 24 カウント/回転、周長 π × 0.0572 m。
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rear_odom import (CH_ODO_L, CH_ODO_LA, CH_ODO_R, CH_ODO_RA, CH_ODO_T,  # noqa: E402
                       TICK_S, RearOdomDecoder)

MPC = math.pi * 0.0572 / 24
TREAD = 0.14


def sim(vfun, T, stuck_right_after=None):
    dec = RearOdomDecoder(MPC, MPC, TREAD)
    dt, t, nb = 1e-4, 0.0, 0.02
    pos, cnt, edge = [0.0, 0.0], [0, 0], [0.0, 0.0]
    out, truth = [], []
    while t < T:
        vc, yaw = vfun(t)
        vs = (vc - yaw * TREAD / 2, vc + yaw * TREAD / 2)
        for i in (0, 1):
            if stuck_right_after is not None and i == 1 and t > stuck_right_after:
                continue
            pos[i] += vs[i] * dt
            c = math.floor(pos[i] / MPC)
            if c != cnt[i]:
                cnt[i], edge[i] = c, t
        t += dt
        if t >= nb:
            nb += 0.02
            for ch, v in ((CH_ODO_T, int(t / TICK_S) & 0xFFFF), (CH_ODO_L, cnt[0] & 0xFFFF),
                          (CH_ODO_LA, min(0xFFFF, int((t - edge[0]) / TICK_S))),
                          (CH_ODO_R, cnt[1] & 0xFFFF), (CH_ODO_RA, min(0xFFFF, int((t - edge[1]) / TICK_S)))):
                r = dec.feed(ch, v)
                if r:
                    out.append(r)
                    truth.append((t, vc, yaw, (pos[0] + pos[1]) / 2))
    return out, truth


def main():
    def prof(t):  # 加速 → 3 m/s → 制動で停止。1.5〜2.5 s は旋回
        v = min(3.0, 2.0 * t) if t < 3 else max(0.0, 3.0 - 2.5 * (t - 3))
        return v, (1.5 if 1.5 < t < 2.5 else 0.0)

    out, tr = sim(prof, 6.0)
    dist = sum(o.d for o in out)
    assert abs(dist - tr[-1][3]) < 0.02, dist
    err = [o.v - v for o, (t, v, _, _) in zip(out, tr) if t > 0.3]
    rms = (sum(e * e for e in err) / len(err)) ** 0.5
    assert rms < 0.08, rms
    assert max(abs(o.yaw_rate - y) for o, (t, _, y, _) in zip(out, tr) if 1.7 < t < 2.4) < 0.15
    assert out[-1].v == 0.0
    out, tr = sim(lambda t: (0.1, 0.0), 3.0)
    assert max(abs(o.v - 0.1) for o, (t, *_) in zip(out, tr) if t > 1) < 0.01
    out, _ = sim(lambda t: (-0.5, 0.0), 2.0)
    assert abs(out[-1].v + 0.5) < 0.02
    out, _ = sim(lambda t: (2.0, 0.0), 3.0, stuck_right_after=1.5)
    assert not out[-1].valid_right and abs(out[-1].v - 2.0) < 0.05
    print(f'OK  距離 {dist:.3f} m、速度の RMS 誤差 {rms:.3f} m/s')


if __name__ == '__main__':
    main()
