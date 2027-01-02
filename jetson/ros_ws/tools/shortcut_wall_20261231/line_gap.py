#!/usr/bin/env python3
"""
線の上をずれなく走れたら、開口の前後で壁とのすき間はいくらか。python3 line_gap.py [線の名前 ...]
--walls を付けると、sim のコースから walls.npy を作り直す。
"""
import os
import sys

import numpy as np

import common as C


def main():
    if '--walls' in sys.argv:
        sys.path.insert(0, os.path.join(C.HERE, '..', '..', 'src', 'minicar_sim', 'scripts'))
        import course
        W = np.array([np.ravel(w)[:4] for w in course.default_course().walls], float)
        print('今の walls.npy と同じ:', np.array_equal(W, C.WALLS))
        np.save(os.path.join(C.HERE, 'walls.npy'), W)
        return
    for name in sys.argv[1:] or ['near_old', 'ln_a3']:
        L = C.Line(name)
        g = C.wall_gap(L.R[:, 0], L.R[:, 1], L.psi)
        print(name, ' 開口から[m]  x y  曲率  すき間[cm]  一番近い所')
        for i in range(0, len(L.R), 2):
            if -1.6 < L.s[i] - L.s_open < 3.0:
                print(f'{L.s[i] - L.s_open:6.2f}  {L.R[i]}  {L.kappa[max(0, i - 3):i + 4].mean():5.2f}  {g[:, i].min():5.1f}  {"後ろ 中 前".split()[int(g[:, i].argmin())]}')


if __name__ == '__main__':
    main()
