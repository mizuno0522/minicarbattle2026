#!/usr/bin/env python3
"""
走った記録の平均の横ずれから、ずれを見込んで逆側へずらした線を作る。

  python3 sweep.py --case base --seeds 14
  python3 make_lines.py /tmp/shortcut_wall/base_nom > 新しい線.yaml

名前の数字はずらす割合 (3 = 30 %)。all = 切り返しから出口の先まで、in = 入口側だけ、out = 出口側だけ、a = 切り返しから開口の先まで (採用は ln_a3)。
"""
import glob
import sys

import numpy as np

import common as C

LINES = [('ln_all3', .3, 6.2, 14), ('ln_all5', .5, 6.2, 14), ('ln_all7', .7, 6.2, 14), ('ln_in5', .5, 8, 10.6), ('ln_out5', .5, 10.0, 13),
         ('ln_a3', .3, 6.2, 11.3), ('ln_a5', .5, 6.2, 11.3)]      # 名前、割合、始まりと終わり (線に沿った距離 [m])


def main():
    L, G, E = C.Line('near_old'), np.arange(6.0, 14.5, 0.06), []
    for f in sorted(glob.glob(sys.argv[1] + '/*.npy')):
        a = np.load(f)
        for lap in (1, 2):
            q = np.array([L.proj(x, y)[:2] for x, y in a[(a[:, C.TRACE.index('lap')] == lap) & (a[:, 1] > 5)][:, 1:3]])
            o = np.argsort(q[:, 0])
            E.append(np.interp(G, q[o, 0], q[o, 1]))
    m = np.convolve(np.pad(np.mean(E, 0), 8, 'edge'), np.hanning(17) / np.hanning(17).sum(), 'valid')
    for name, gain, s0, s1 in LINES:
        ss = L.s[:-1]
        tp = np.clip((ss - s0) / .8, 0, 1) * np.clip((s1 - ss) / .8, 0, 1)
        off = -gain * np.interp(ss, G, m) * tp * tp * (3 - 2 * tp)
        Q = L.R + off[:, None] * np.c_[-np.sin(L.psi), np.cos(L.psi)]
        for _ in range(3):
            Q[1:-1] = (Q[:-2] + 2 * Q[1:-1] + Q[2:]) / 4
        P = np.vstack([Q, Q[:1]])                                      # 6 cm おきに並べ直す
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
        n = round(d[-1] / .06)
        u = np.arange(n) * d[-1] / n
        Q = np.c_[np.interp(u, d, P[:, 0]), np.interp(u, d, P[:, 1])]
        t = np.unwrap(np.arctan2(*np.diff(np.vstack([Q, Q[:2]]), axis=0).T[::-1]))
        k = np.convolve(np.diff(t) / (d[-1] / n), np.ones(5) / 5, 'same')[(u > 6) & (u < 14)]
        print(f'{name}: 長さ {d[-1]:.2f} m、曲率の最大 左 {k.max():.2f} 右 {k.min():.2f}', file=sys.stderr)
        print(f'{name}:\n  total_length_m: {d[-1]:.3f}\n  waypoints:\n' + ''.join(f'  - [{x:.3f}, {y:.3f}]\n' for x, y in Q), end='')


if __name__ == '__main__':
    main()
