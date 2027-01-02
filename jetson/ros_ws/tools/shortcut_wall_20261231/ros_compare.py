#!/usr/bin/env python3
"""
本物の ROS 2 の記録を比べる。python3 ros_compare.py [記録のフォルダか .npz (既定 results/ros_runs.npz)] [--fig compare.png]
記録の列: t x y yaw v 周 接触の数 段階 推定x 推定y (ros_eval.py --trace)
"""
import glob
import os
import sys

import numpy as np

import common as C

CASES = [('base', 'near_old', '#c0392b', '直す前'), ('a3c', 'ln_a3', '#2e8b57', '線 + 追従'), ('a3cz2', 'ln_a3', '#1f6fb2', '採用した案\n(+ 区間 2 m/s)')]


def load(p):
    if p.endswith('.npz'):
        z = np.load(p)
        return {k: z[k] for k in z.files}
    return {os.path.basename(f)[:-4]: np.load(f) for f in sorted(glob.glob(p + '/*.npy'))}


def main():
    av, fig = sys.argv[1:], ''
    if '--fig' in av:
        i = av.index('--fig')
        fig = av[i + 1]
        del av[i:i + 2]
    D, per_lap = load(av[0] if av else os.path.join(C.HERE, 'results', 'ros_runs.npz')), {}
    for c, *_ in CASES:
        g_exit, other = [], []
        for k in sorted(x for x in D if x.rsplit('_', 1)[0] == c):
            a = D[k][D[k][:, 4] > .05]
            g, ex = C.wall_gap(a[:, 1], a[:, 2], a[:, 3]).min(0), C.at_exit(a[:, 1], a[:, 2])
            g_exit += [g[ex & (a[:, 5] == n)].min() for n in range(3) if (ex & (a[:, 5] == n)).any()]
            o = np.nonzero(~ex)[0]
            j = o[np.argmin(g[o])]
            other.append((round(float(g[j]), 1), round(float(a[j, 1]), 1), round(float(a[j, 2]), 1)))
        if g_exit:
            per_lap[c] = g_exit
            print(f'{c:6s} {len(g_exit)} 周  出口のすき間 平均 {np.mean(g_exit):.1f} 最小 {min(g_exit):.1f} cm  ほかの最小 (cm, x, y) {min(other)}')
    if not fig:
        return
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    have = {f.name for f in font_manager.fontManager.ttflist}
    plt.rcParams.update({'font.family': next((n for n in ('Hiragino Sans', 'Noto Sans CJK JP', 'IPAexGothic') if n in have), 'sans-serif'), 'font.size': 11})
    f, ax = plt.subplots(1, 3, figsize=(16, 6.2), gridspec_kw=dict(width_ratios=[1, 1, .75]), layout='constrained')
    for b, (c, line, col, title) in ((ax[0], CASES[0]), (ax[1], CASES[2])):
        for w in C.WALLS:
            b.plot(w[[0, 2]], w[[1, 3]], color='#222', lw=3)
        b.plot(*C.read_line(line).T, '--', color='#777', lw=1.5, label='走る線 (目標)')
        for n, k in enumerate(x for x in D if x.rsplit('_', 1)[0] == c):
            a = D[k][D[k][:, 4] > .05]
            b.plot(a[:, 1], a[:, 2], color=col, lw=.8, alpha=.7, label=None if n else '後ろ車軸の実際の道')
        b.set(xlim=(6.2, 10.4), ylim=(.4, 5.0), aspect='equal', title=title.replace('\n', ' '), xlabel='x [m]', ylabel='y [m]')
        b.legend(loc='lower left', fontsize=9)
    arrow = dict(arrowstyle='->')
    ax[0].annotate('① 左の折り返しで外へふくらみ、\n次の右へ切り返すのが遅れる', (8.0, 2.73), (6.3, 1.2), fontsize=10, arrowprops=arrow)
    ax[0].annotate('② 右いっぱいに切っても\n約 25 cm 外へ流れる', (6.83, 3.75), (7.55, 3.5), fontsize=10, arrowprops=arrow)
    ax[0].annotate('③ 車の前がこの壁に触れる', (7.62, 4.66), (8.25, 4.75), fontsize=10, arrowprops=arrow)
    for k, (c, _, col, _) in enumerate(CASES):
        g = per_lap.get(c, [])
        if g:
            ax[2].plot(k + np.linspace(-.18, .18, len(g)), g, 'o', color=col, ms=7, alpha=.8)
            ax[2].plot([k - .28, k + .28], [np.mean(g)] * 2, color=col, lw=2)
            ax[2].text(k, max(g) + 1, f'平均 {np.mean(g):.0f} cm', ha='center')
    ax[2].axhline(0, color='#222', lw=2)
    ax[2].text(-.45, 0, ' 0 = 壁に接触', va='top', fontsize=9)
    ax[2].set(xticks=range(3), xticklabels=[c[3] for c in CASES], ylabel='近道の出口の壁とのすき間 [cm] (1 点 = 1 周)', ylim=(-2, 27), xlim=(-.5, 2.5))
    ax[2].spines[['top', 'right']].set_visible(False)
    f.savefig(fig, dpi=150)


if __name__ == '__main__':
    main()
