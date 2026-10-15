#!/usr/bin/env python3
"""route.yaml の任意の線で準定常の周回時間。usage: qss_routes.py <route> vmax,ay,acc,brk ..."""
import sys, yaml, numpy as np
sys.path.insert(0, '/home/jetson/ros_ws/tools/sweep'); from qss_lap import lap_time
R = yaml.safe_load(open('/home/jetson/ros_ws/src/minicar_planning/config/route.yaml'))
P = np.array(R[sys.argv[1]]['waypoints'], float)
for c in sys.argv[2:]:
    t, L = lap_time(P, *map(float, c.split(',')))
    print(f'{sys.argv[1]:14s} L={L:.2f}m  vmax,ay,acc,brk={c:20s} → {t:.2f} s')
