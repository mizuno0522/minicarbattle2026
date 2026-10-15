#!/usr/bin/env python3
"""近道の候補と外周の線をコースの上に描く (2026-10-15)。"""
import sys, numpy as np, yaml
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/lines'); import local_relax as lr
from course import GIMMICK_AREAS
d = yaml.safe_load(open(lr.ROUTE))
fig, ax = plt.subplots(figsize=(12, 7.2))
for w in lr.course.WALLS_M: ax.plot([w[0], w[2]], [w[1], w[3]], 'k-', lw=2)
for w in lr.EW: ax.plot([w[0], w[2]], [w[1], w[3]], color='gray', lw=2, ls='--')
for n, x0, y0, x1, y1 in GIMMICK_AREAS:
    ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, alpha=0.15, color={'ROUGH': 'c', 'SLOPE': 'orange', 'TUNNEL': 'k'}.get(n, 'g')))
ax.plot([6.35, 7.35], [3.3, 3.3], color='lime', lw=6, alpha=0.6, label='LiDAR で抜けた開口 (x 6.35〜7.35)')
for nm, c, lw in [('outer_w_hoio', 'tab:blue', 1.5), ('shortcut', 'tab:red', 1.2), ('sc_r090', 'tab:purple', 1.8), ('scg_r085', 'tab:green', 2.2)]:
    P = np.asarray(d[nm]['waypoints']); P = np.vstack([P, P[:1]])
    ax.plot(P[:, 0], P[:, 1], color=c, lw=lw, label=f'{nm} ({d[nm]["total_length_m"]:.1f} m)')
ax.set_aspect('equal'); ax.legend(loc='lower center', ncol=3, fontsize=9); ax.set_title('近道の作り直し: 外周の真ん中の U ターンを坂の開口へ (灰の点線 = LiDAR で見つけた地図に無い物)')
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
fig.savefig('lines_sc.png', dpi=90, bbox_inches='tight')
