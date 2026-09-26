#!/usr/bin/env python3
"""参照線の候補の比較: 周長・曲率 2.13 超えの点数・準定常の周回時間 (3 種の車両)。"""
import sys
import numpy as np
import yaml
sys.path.insert(0, '/home/jetson/ros_ws/tools/sweep')
from qss_lap import lap_time    # noqa: E402
CARS = [(3, 7.2, 2.4, 6), (6, 7.2, 5, 6), (6, 8.3, 5, 6)]
print('線                          周長   κ>2.13  κmax   準定常 [今の車両 / 6m/s / 6m/s+μ1.0]')
for f in sys.argv[1:]:
    P = np.array(yaml.safe_load(open(f))['shortcut']['waypoints'], float)
    Pc = np.vstack([P, P[:1]]); d = np.diff(Pc, axis=0); ds = np.hypot(*d.T)
    h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    k = np.abs(np.gradient(h)) / np.maximum(ds, 1e-6)
    k = np.convolve(np.r_[k[-3:], k, k[:3]], np.ones(7) / 7, 'valid')
    print(f'{f.split("/")[-1]:26s} {ds.sum():6.2f} {int((k > 2.13).sum()):6d} {k.max():6.2f}  ',
          ' / '.join(f'{lap_time(P, *c)[0]:.2f}' for c in CARS))
