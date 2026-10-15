#!/usr/bin/env python3
"""他チーム (Team2) の 4 区間に合わせて、実機 (truth_*.npz) と sim (bag_*) の 1 周の区間時間・平均速度・最高速度を出す (2026-10-15)。
区間: 手前直線 (y<1.9, x 1.5〜8.4) / トンネル〜低高μ (x>=8.4 か 真ん中 y 1.9〜4.9) / 奥の直線 (y>=4.9, x 1.5〜8.4) / 左側 (x<1.5)。
1 周目 (発進) は外し、2 周目以降の各通過の中央値。usage: seg4.py <npz|bag_dir> ..."""
import sys, os, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/scratchpad/sim_real1012')
import importlib.util
spec = importlib.util.spec_from_file_location('sc', '/home/jetson/ros_ws/scratchpad/sim_real1012/sector_cmp.py')
src = open(spec.origin).read().split('R = {}')[0]   # load() と Z だけ使う
g = {}; exec(src, g); load = g['load']
NM = ['手前直線', 'トンネル〜低高μ', '奥の直線', '左側']
def zone(x, y):
    z = np.full(len(x), 1)
    z[(y < 1.9) & (x >= 1.5) & (x < 8.4)] = 0
    z[(y >= 4.9) & (x >= 1.5) & (x < 8.4)] = 2
    z[x < 1.5] = 3
    return z
for s in sys.argv[1:]:
    t, x, y, v = load(s.rstrip('/'))[:4]
    z = zone(x, y); dt = np.diff(t, prepend=t[0]); dt[dt > 0.2] = 0
    # 通過ごとに区切る (同じ区間が続く塊)
    cuts = np.where(np.diff(z) != 0)[0] + 1
    segs = [(z[a], a, b) for a, b in zip(np.r_[0, cuts], np.r_[cuts, len(z)]) if dt[a:b].sum() > 0.25]
    per = {i: [] for i in range(4)}
    first = True
    for zi, a, b in segs:
        if first and zi != 3: continue        # 発進の 1 周目 (左側に入るまで) を飛ばす
        first = False
        vv = v[a:b][np.isfinite(v[a:b])]
        per[zi].append((dt[a:b].sum(), np.nansum(v[a:b] * dt[a:b]) / max(dt[a:b].sum(), 1e-6), vv.max() if len(vv) else np.nan))
    per = {i: p[:-1] if len(p) > 2 else p for i, p in per.items()}   # 最後 (止まる途中) を外す
    nm = os.path.basename(s.rstrip('/'))
    row = [np.median(np.array(per[i]), 0) if per[i] else (np.nan,) * 3 for i in range(4)]
    print(f'{nm:38s} ' + '  '.join(f'{NM[i]} {r[0]:4.1f}s 平均{r[1]:3.1f} 最高{r[2]:3.1f}' for i, r in enumerate(row)) + f'  計 {sum(r[0] for r in row):5.2f}s')
