#!/usr/bin/env python3
"""race.launch.py を ROS なしで読み、線ごとの値 (line_next_near.yaml) が next_near のときだけノードに届くかを見る。"""
import os
import sys
import tempfile

import common as C  # noqa: F401  sim_noros を読めるようにする
import mini_launch
import mini_ros

SRC = os.path.realpath(os.path.join(C.HERE, '..', '..', 'src'))
mini_ros.install(SRC, tempfile.mkdtemp())
mini_launch.install()
import ament_index_python.packages as A  # noqa: E402

A.PackageNotFoundError = type('PackageNotFoundError', (Exception,), {})
ok = True
for r in ('next_near', 'next_outer'):
    for s in mini_launch.load(SRC + '/minicar_bringup/launch/race.launch.py', dict(vehicle='m05real', route_name=r, line_sight='true', v_max='3.0', mode='qualify')):
        want = {'mppi_controller': ('w_cte', 52.6), 'route_guide': ('speed_zones', '6.3,1.0,9.4,3.6,2.0')}.get(s['name'])
        if want:
            v = s['params'].get(want[0])
            good = (v == want[1]) == (r == 'next_near')
            ok &= good
            print('OK' if good else 'NG', r, s['name'], want[0], '=', v)
sys.exit(not ok)
