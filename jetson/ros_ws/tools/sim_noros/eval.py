#!/usr/bin/env python3
"""
docs/line_sight_eval.md の比較を、ROS なしの sim (run.py) でまとめて走らせる。

  python3 eval.py [--seeds 5] [--jobs 4] [--dir 出力先] [--line near,outer] [--case 0,1,2] [追加の引数:=値 ...]

段階: 0 = 今までの設定 / 1 = + 点のずれ直し / 2 = + 線に沿った見通し / x = 2 に舵の遅れ 0.12 を足す (使わない。近道で壁に当たる)
"""
import concurrent.futures as cf
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
# 実車 (10/12・10/14 の実測) の車: vehicle_m05real.yaml の頭に書いてある引数をそろえる。欠けると 0.6〜0.9 m/s で頭打ちになる
CAR = ('use_lidar:=true vehicle:=m05real wheel_sensor:=rear_ir throttle_map:=esc real_fwd_gain:=10.5 real_fwd_offset:=0.075 '
       'real_v_max:=3.6 rpm_model_max_throttle:=0.38').split()
LINE = dict(near='route_name:=next_near lap_length_m:=28.0'.split(),
            outer='route_name:=next_outer lap_length_m:=36.7 use_shortcut:=false'.split())
LS = ['grid_motion_comp:=true', 'line_sight:=true', 'pose_speed_err:=0.07']
CASE = {'0': [], '1': LS[:1], '2': LS, 'x': ['steer_tau_s:=0.12', *LS]}


def one(tag, args):
    r = subprocess.run([sys.executable, f'{HERE}/run.py', *args], capture_output=True, text=True)
    open(tag + '.txt', 'w').write(r.stdout + r.stderr)
    for line in r.stdout.splitlines():
        if line.startswith('RESULT '):
            return json.loads(line[7:])
    return dict(error=(r.stderr.strip().splitlines() or ['?'])[-1])


def main():
    av, o = sys.argv[1:], {}
    for k, d in (('--seeds', '5'), ('--jobs', '4'), ('--dir', '/tmp/sim_noros'), ('--line', 'near,outer'), ('--case', '0,1,2'), ('--v', '3.0')):
        o[k] = d
        if k in av:
            i = av.index(k)
            av.pop(i)
            o[k] = av.pop(i)
    os.makedirs(o['--dir'], exist_ok=True)
    jobs = {}
    with cf.ThreadPoolExecutor(int(o['--jobs'])) as ex:
        for ln in o['--line'].split(','):
            for c in o['--case'].split(','):
                for s in range(1, int(o['--seeds']) + 1):
                    tag = f"{o['--dir']}/{ln}_v{o['--v']}_c{c}_s{s}"
                    jobs[ln, c, s] = ex.submit(one, tag, ['--log', '--seed', str(s), '--csv', tag + '.csv', *CAR, 'mode:=qualify',
                                                          *LINE[ln], f"v_max:={o['--v']}", *CASE[c], *av])
    for ln in o['--line'].split(','):
        for c in o['--case'].split(','):
            rs = [jobs[ln, c, s].result() for s in range(1, int(o['--seeds']) + 1)]
            for s, r in enumerate(rs, 1):
                if 'error' in r:
                    print(ln, c, s, '起動できず', r['error'])
            rs = [r for r in rs if 'error' not in r]
            fin = [r for r in rs if r['finished']]
            f = lambda k: [r[k] for r in rs]  # noqa: E731
            print(f"{ln:5s} v{o['--v']} 段階{c} 完走 {len(fin)}/{len(rs)}  周 {[r['laps'] for r in rs]}  接触 {f('wall_hits')} すき間cm {[(r['gap_cm'], *r['gap_at']) for r in rs]} 復帰 {f('recovery')} "
                  f"止まった秒 {f('stopped_s')} 最高 {max(f('vmax'), default=0)} 位置95% {f('err95_cm')} 確かな割合 {f('sure')}")


if __name__ == '__main__':
    main()
