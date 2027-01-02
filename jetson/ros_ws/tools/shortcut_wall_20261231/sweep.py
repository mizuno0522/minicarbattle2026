#!/usr/bin/env python3
"""
設定の案 x 車のずれ を、ROS なしの sim でまとめて走らせる。

  python3 sweep.py --case base,a3c,a3cz2 [--dev nom,late] [--seeds 4] [--jobs 6]
  python3 sweep.py --case now --course outer           外周に影響がないか
  python3 sweep.py --case now --parked 6.86,3.3        決勝用の設定で、近道の開口に車を止める
  python3 sweep.py --list

案の base は直す前の線 (lines.yaml の near_old)。now は今の main の next_near のまま。
走行の記録は $SHORTCUT_WALL_OUT (既定 /tmp/shortcut_wall) の下。analyze.py・make_lines.py がこれを読む。
"""
import argparse
import concurrent.futures as cf
import json
import os

import numpy as np

import common as C

KAPPA = [-1.24, -1.19, -1.09, -1.0, -0.9, -0.8, -0.64, -0.45, -0.28, -0.12, 0.0, 0.13, 0.28, 0.48, 0.63, 0.82, 0.92, 1.03, 1.13, 1.24, 1.34]


def S(**k):
    return sum([['--set', f'mppi_controller.{a}={b}'] for a, b in k.items()], [])


def Z(v):                                  # 左の折り返しから開口までの速さの上限 [m/s]
    return S(use_route_speed_cap='true') + ['--set', f"route_guide.speed_zones='6.3,1.0,9.4,3.6,{v}'"]


def lock(f):                               # 舵の端の曲がりを f 倍に (車の側だけ。MPPI は知らない)
    return ['--set', 'vehicle_sim.steer_curve_kappa=' + str([round(k * f, 4) for k in KAPPA])]


H3, H2, W2 = S(arc_step2_m=.3, n_steps1=10), S(arc_step2_m=.2, n_steps1=10), S(w_cte=52.6)
OLD = 'near_old'
CASE = {  # 名前: (線, 足す設定)
    'now': ('next_near', []), 'base': (OLD, []),
    # 1 つずつ変える
    'hz2.5': (OLD, H3), 'hz2.0': (OLD, H2), 'hz2.9': (OLD, S(arc_step2_m=.3, n_steps1=8)),     # 先読みを伸ばす
    'tau.18': (OLD, S(steer_tau_s=.18)), 'tau.15': (OLD, S(steer_tau_s=.15)), 'dc.13tau.15': (OLD, S(delay_comp_s=.13, steer_tau_s=.15)),
    'c': (OLD, W2), 'head.5': (OLD, S(w_head=5.0)), 'wallinf.35': (OLD, S(wall_inf_m=.35)),
    'ay4.5': (OLD, S(ay_limit=4.5)), 'ay3.5': (OLD, S(ay_limit=3.5)), 'decel1.5': (OLD, S(decel=1.5)), 'rateup1.5': (OLD, S(v_cmd_rate_up=1.5)),
    'vmax2.6': (OLD, ['v_max:=2.6']), 'z': (OLD, Z(1.8)),
    **{n: (n, []) for n in ('ln_all3', 'ln_all5', 'ln_all7', 'ln_in5', 'ln_out5', 'ln_a3', 'ln_a5')},
    # 組み合わせ
    'hz2.5c': (OLD, H3 + W2), 'hz2.5wi': (OLD, H3 + S(wall_inf_m=.35)), 'ln_all5hz': ('ln_all5', H3), 'ln_all3c': ('ln_all3', W2),
    'cz': (OLD, W2 + Z(1.8)), 'hcz': (OLD, H3 + W2 + Z(1.8)), 'a3z': ('ln_a3', Z(1.8)), 'a3hcz': ('ln_a3', H3 + W2 + Z(1.8)),
    'a3c': ('ln_a3', W2), 'a3cz': ('ln_a3', W2 + Z(1.8)), 'a3cz2': ('ln_a3', W2 + Z(2.0)),     # a3cz2 が採用した案
    # 舵の遅れを実測して steer_tau_s に入れた場合 (--dev late と組む)
    'baset': (OLD, S(steer_tau_s=.27)), 'a3ct': ('ln_a3', W2 + S(steer_tau_s=.27)), 'a3cz2t': ('ln_a3', W2 + Z(2.0) + S(steer_tau_s=.27)),
}
DEV = {  # 車の側のずれ: (足す設定, 環境変数)
    'nom': ([], {}), 'late': ([], {'MINICAR_SIM_STEER_TAU': '0.14'}), 'late3': ([], {'MINICAR_SIM_STEER_TAU': '0.12'}),
    'early': ([], {'MINICAR_SIM_STEER_TAU': '0.04'}), 'lock-7%': (lock(.93), {}), 'lock-4%': (lock(.96), {}), 'lock+5%': (lock(1.05), {}),
    'cpu1.5': ([], {'NOROS_COST': '1.5'}), 'cpu2.5': ([], {'NOROS_COST': '2.5'}),
}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--case', default='base,a3cz2')
    p.add_argument('--dev', default='nom')
    p.add_argument('--seeds', type=int, default=4)
    p.add_argument('--jobs', type=int, default=6)
    p.add_argument('--course', default='near', choices=('near', 'outer'))
    p.add_argument('--parked', default='', help='x,y に車を止め、final_cars:=true で 45 秒走らせる')
    p.add_argument('--list', action='store_true')
    o = p.parse_args()
    if o.list:
        print('案  ', *CASE)
        print('ずれ', *DEV)
        return
    route, ghost, more = C.route_file(), None, []
    if o.parked:
        ghost, more = os.path.join(C.OUT, 'parked.csv'), ['mode:=final', 'final_cars:=true']
        open(ghost, 'w').write('t,x,y,yaw,v\n' + ''.join(f'{t},{o.parked},1.57,0\n' for t in (0, 1, 100)))

    def one(c, d, s):
        line, args = CASE[c]
        d_args, env = DEV[d]
        folder = os.path.join(C.OUT, f'{c}_{d}' + ('_outer' if o.course == 'outer' else '') + ('_parked' if ghost else ''))
        os.makedirs(folder, exist_ok=True)
        tr = os.path.join(folder, f's{s:02d}.npy')
        q = C.run('next_outer' if o.course == 'outer' else line, s, [*args, *d_args, *more], env, tr, route, o.course, ghost, 45 if ghost else None)
        if 'err' not in q:
            q.update(C.summarize(np.load(tr)))
            json.dump(q, open(tr[:-3] + 'json', 'w'), ensure_ascii=False)
        return q

    with cf.ThreadPoolExecutor(o.jobs) as ex:
        F = {(c, d): [ex.submit(one, c, d, s) for s in range(1, o.seeds + 1)] for c in o.case.split(',') for d in o.dev.split(',')}
        for (c, d), f in F.items():
            q = [x.result() for x in f]
            bad, q = [x['err'] for x in q if 'err' in x], [x for x in q if 'err' not in x]
            if bad:
                print(f'{c} {d}: {len(bad)} 本が起動しなかった: {bad[0]}', flush=True)
            if not q:
                continue
            g = [v for x in q for v in x['exit_cm'][1:] if v is not None] or [float('nan')]
            lp = [v for x in q for v in x['laps'][1:3]] or [float('nan')]
            n = min(q, key=lambda x: x['other_cm'])
            print(f"{c:10s} {d:8s} 完走 {sum(x['finished'] for x in q)}/{len(q)}  1 周 {np.mean(lp):5.2f} 秒  出口 平均 {np.mean(g):4.1f} 最小 {min(g):4.1f} cm  "
                  f"接触 {sum(x['wall_hits'] for x in q)}  ほかの最小 {n['other_cm']:.1f} cm {n['other_at']}", flush=True)


if __name__ == '__main__':
    main()
