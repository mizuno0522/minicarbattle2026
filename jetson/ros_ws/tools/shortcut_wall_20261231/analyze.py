#!/usr/bin/env python3
"""
どこでずれが始まるかを見る。sweep.py の記録を、開口からの距離ごとに並べる。

  python3 analyze.py /tmp/shortcut_wall/base_nom --line near_old [--from -1.6 --to 2.8 --step 0.2] [--plot 図.png]

出るもの: 距離ごとの平均とばらつき、一番狭い時の車の状態、各地点の値と出口のすき間の相関 (±1 に近い地点が原因の候補)。
手前の切り返しを見るには --from -7 --to -0.6 --step 0.3。
"""
import argparse
import glob

import numpy as np

import common as C

NAMES = 'v vcmd e_cm dyaw cmd steer kappa 前後cm 横cm 向き gap x y alat'.split()


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('dir')
    p.add_argument('--line', default='near_old', help='走らせた線の名前')
    p.add_argument('--from', dest='lo', type=float, default=-1.6)
    p.add_argument('--to', type=float, default=2.8)
    p.add_argument('--step', type=float, default=0.2)
    p.add_argument('--plot', default='')
    o = p.parse_args()
    L, files = C.Line(o.line), sorted(glob.glob(o.dir + '/*.npy'))
    if not files:
        raise SystemExit(f'記録が無い: {o.dir}')
    grid, V, M = np.arange(o.lo, o.to, o.step), [], []
    for f in files:
        a = np.load(f)
        A = {c: a[:, i] for i, c in enumerate(C.TRACE)}
        ss, e, th = np.array([L.proj(x, y) for x, y in zip(A['x'], A['y'])]).T
        dyaw, dx, dy, c, s = wrap(A['yaw'] - th), A['ex'] - A['x'], A['ey'] - A['y'], np.cos(A['yaw']), np.sin(A['yaw'])
        al, la, ey = dx * c + dy * s, -dx * s + dy * c, wrap(A['eyaw'] - A['yaw'])            # 推定の位置のずれ (前後・横・向き)
        cols = (A['v'], A['vcmd'], e * 100, np.degrees(dyaw), A['cmd'], A['steer'], A['r'] / np.maximum(.3, A['v']), al * 100, la * 100,
                np.degrees(ey), A['gap'] * 100, A['x'], A['y'], A['alat'])
        for lap in range(3):
            w = (A['lap'] == lap) & (ss > L.s_open + min(o.lo, -2) - .3) & (ss < L.s_open + 3.2) & (A['t'] > 4)
            k = np.nonzero(w & C.at_exit(A['x'], A['y']))[0]
            if w.sum() < 20 or not len(k):
                continue
            i = np.argsort(ss[w], kind='stable')
            V.append([np.interp(L.s_open + grid, ss[w][i], v[w][i]) for v in cols])
            j = k[np.argmin(A['gap'][k])]
            M.append([v[j] for v in cols])
    V, M = np.array(V), np.array(M)
    print('開口から[m] ' + ' '.join(f'{n:>10s}' for n in NAMES) + '   線の曲率')
    for i, g in enumerate(grid):
        k = int(np.argmin(abs(L.s[:-1] - L.s_open - g)))
        print(f'{g:9.1f}   ' + ' '.join(f'{V[:, j, i].mean():6.2f}±{V[:, j, i].std():<4.2f}'[:11] for j in range(len(NAMES))), f'{L.kappa[max(0, k - 2):k + 3].mean():6.2f}')
    G = M[:, NAMES.index('gap')]
    print(f'\n{len(G)} 周  出口のすき間 平均 {G.mean():.1f} ばらつき {G.std():.1f} 最小 {G.min():.1f} cm')
    print('一番狭い時の平均:', ' '.join(f'{n}={v:.2f}' for n, v in zip(NAMES, M.mean(0))))
    print('\n出口のすき間との相関 (左から、上の表の地点の順)')
    for n in ('v', 'e_cm', 'dyaw', 'cmd', '前後cm', '横cm', '向き'):
        j = NAMES.index(n)
        print(f'{n:6s}', ' '.join(f'{np.corrcoef(V[:, j, i], G)[0, 1]:5.2f}' if V[:, j, i].std() > 1e-9 else '  -  ' for i in range(len(grid))))
    if o.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        ax = plt.subplots(figsize=(13, 8))[1]
        for w in C.WALLS:
            ax.plot(w[[0, 2]], w[[1, 3]], 'k', lw=2)
        ax.plot(*np.vstack([L.R, L.R[:1]]).T, 'b--', lw=1)
        for i in range(0, len(L.R), 17):
            ax.text(*L.R[i], f'{L.s[i]:.1f}', fontsize=7, color='b')
        for f in files[:8]:
            a = np.load(f)
            ax.plot(a[:, 1], a[:, 2], lw=.6)
        ax.set_aspect('equal')
        plt.savefig(o.plot, dpi=80, bbox_inches='tight')


if __name__ == '__main__':
    main()
