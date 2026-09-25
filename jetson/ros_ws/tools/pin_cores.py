#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""起動済みの ROS ノードにコア割り当て (taskset) を当てる。設計記録「スレッド優先度とコア割り当て」の②。

  ros2 launch minicar_bringup race.launch.py ...      # 先に起動しておく
  python3 tools/pin_cores.py                          # 既定の規則を当てる
  python3 tools/pin_cores.py --show                   # 当てずに、いまの割り当てを表示
  python3 tools/pin_cores.py --reset                  # 全コアへ戻す

Jetson Orin Nano (6 コア) の既定の規則:
  制御 (帯 A/B): mppi_controller / cmd_arbiter / arduino_bridge   → コア 5 を専有
  sim 側 (実車には無い): vehicle_sim / sim_viz / bench_eval        → コア 3-4
  それ以外 (知覚・融合・計画・BT・録画ほか)                        → コア 0-2 (実車は 0-4)

sim の A/B (2026-09-19、qualify_full / nocam 各 3 本ずつ、救済0・接触0):
  MPPI solve p95  14.8 → 11.1 ms (full) / 12.6 → 10.5 ms (nocam)
  cte p95         0.171 → 0.159 m      / 0.173 → 0.152 m
  タイム +0.2〜0.3 s (帰無の散らばりの内側)。中央値 (約 7 ms) は変わらない = 効くのは割り込まれた時の裾。

★優先度 (SCHED_FIFO) は当てない。効果の順は ②コア分割 → ③FIFO+mlockall で、②だけなら root 不要・
  制御が暴走しても他コアは生きているので安全に試せる。実車では 10/10 の走行前チェック (S5) で
  `ros2 topic hz` と bag の /mppi/diag を見て採否を決める。
"""
import argparse
import os
import subprocess

CONTROL = ('mppi_controller', 'cmd_arbiter', 'arduino_bridge')
SIM_SIDE = ('vehicle_sim', 'sim_viz', 'bench_eval')
SKIP = ('pin_cores', 'ros2 launch', 'ros2 topic', 'ros2 bag', 'benchmark.py', 'night2')


def ros_python_procs():
    out = subprocess.run(['pgrep', '-af', 'python3'], capture_output=True, text=True).stdout
    for line in out.splitlines():
        pid, _, cmd = line.partition(' ')
        if ('ros_ws' in cmd or '/opt/ros' in cmd or 'minicar' in cmd) and not any(k in cmd for k in SKIP):
            yield pid, cmd


def main():
    n = os.cpu_count() or 6
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--control', default=str(n - 1), help='制御ノードのコア (既定: 最後の 1 コア)')
    ap.add_argument('--sim', default=f'{n - 3},{n - 2}', help='sim 側のコア')
    ap.add_argument('--rest', default=None, help='それ以外のコア (既定: sim があれば 0..n-4、無ければ 0..n-2)')
    ap.add_argument('--show', action='store_true')
    ap.add_argument('--reset', action='store_true')
    a = ap.parse_args()
    procs = list(ros_python_procs())
    has_sim = any(any(k in cmd for k in SIM_SIDE) for _, cmd in procs)
    rest = a.rest or (f'0-{n - 4}' if has_sim else f'0-{n - 2}')
    for pid, cmd in procs:
        name = next((w for w in cmd.split() if w.endswith('.py')), cmd)[-40:]
        if a.show:
            cur = subprocess.run(['taskset', '-cp', pid], capture_output=True, text=True).stdout.strip()
            print(f'{name:42s} {cur.split(":")[-1].strip()}')
            continue
        cores = (f'0-{n - 1}' if a.reset else a.control if any(k in cmd for k in CONTROL)
                 else a.sim if any(k in cmd for k in SIM_SIDE) else rest)
        r = subprocess.run(['taskset', '-a', '-cp', cores, pid], capture_output=True, text=True)
        print(f'{name:42s} → {cores}' + ('' if r.returncode == 0 else f'  ★失敗: {r.stderr.strip()[:60]}'))
    if not procs:
        print('対象のノードが見つからない (先に ros2 launch で起動しておく)')


if __name__ == '__main__':
    main()
