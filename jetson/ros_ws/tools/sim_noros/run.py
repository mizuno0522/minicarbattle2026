#!/usr/bin/env python3
"""
ROS 2 の無い PC で sim.launch.py と同じ構成を動かして採点する (mini_ros.py の説明も参照)。

  python3 run.py [--seed 1] [--time 60] [--ghost 相手.csv] [--ghost2 相手.csv] [--csv 出力.csv] [--trace 出力.npy] [--log] [--set ノード.パラメータ=値] 引数:=値 ...
  python3 run.py use_lidar:=true vehicle:=m05real wheel_sensor:=rear_ir mode:=qualify route_name:=next_near lap_length_m:=28.0 v_max:=3.0

起動ファイルを読んで、起動するはずのノードを全部この中で動かす。RViz・Unity・カメラは動かさない。
要るもの: Python 3.10 以上、numpy、PyYAML、opencv-python (合成カメラの読み込みだけ)。
--trace は 0.02 秒ごとの車の中身を残す (列の名前は TRACE)。
最後の 1 行 (RESULT) が結果。タイムは真の位置がスタート位置の線を横切った時刻から出す (車の推定は使わない)。
"""
import json
import math
import os
import re
import sys
import tempfile

for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
    os.environ.setdefault(_v, '1')
HERE = os.path.dirname(os.path.realpath(__file__))
SRC = os.path.realpath(os.path.join(HERE, '..', '..', 'src'))
sys.path.insert(0, HERE)
import runpy  # noqa: E402

import numpy as np  # noqa: E402
import yaml  # noqa: E402

import mini_launch  # noqa: E402
import mini_ros as R  # noqa: E402

SKIP = {'rviz2', 'ros_tcp_endpoint'}


def opt(av, name, default=None, flag=False):
    if name not in av:
        return default
    i = av.index(name)
    av.pop(i)
    return True if flag else av.pop(i)


def spawn(path, spec, argv=()):
    """ノードのスクリプトを、ros2 run と同じく __main__ として動かし、spin の所で戻る"""
    R.W.spec, old, op = spec, sys.argv, list(sys.path)
    sys.argv = [path, *argv]
    sys.path.insert(0, os.path.dirname(path))
    try:
        runpy.run_path(path, run_name='__main__')
    except R.Spun:
        pass
    finally:
        sys.argv, R.W.spec, sys.path[:] = old, None, op


# --trace の列。steer: 実際の舵、cmd: 舵の指令、ex ey eyaw: 推定の位置、sest vest: MPPI の中の舵と速さ、gap gr gf: 壁とのすき間 (最小・後ろ・前) [m]
TRACE = 't x y yaw v vy r steer cmd ex ey eyaw sest vcmd vest gap gr gf hits lap alat'.split()


def main():
    av = sys.argv[1:]
    seed, limit = int(opt(av, '--seed', 1)), float(opt(av, '--time', 90))
    ghosts, out = [opt(av, '--ghost'), opt(av, '--ghost2')], opt(av, '--csv')
    trace, rows = opt(av, '--trace'), []
    show = opt(av, '--log', False, True)
    sets = []                             # --set ノード.パラメータ=値 (yaml を書き換えずに試す。何回でも)
    while '--set' in av:
        k, v = opt(av, '--set').split('=', 1)
        sets.append((*k.split('.', 1), yaml.safe_load(v)))
    args = dict(a.split(':=', 1) for a in av)
    args.update(rviz='false', viz='false')
    if any(ghosts):
        args['race_physics'] = 'true'
    tmp = tempfile.mkdtemp(prefix='sim_noros_')
    R.install(SRC, tmp)
    mini_launch.install()
    R.patch_time()
    W = R.W
    W.rng.seed(seed)
    np.random.seed(seed)
    specs = [s for s in mini_launch.load(f'{SRC}/minicar_sim/launch/sim.launch.py', args) if s['package'] not in SKIP]
    for node, k, v in sets:
        next(s for s in specs if s['name'] == node)['params'][k] = v
    # 実機と同じく、起動の時刻はノードごとにばらつく (タイマーの重なり方が走行ごとに変わる)
    for s in specs:
        W.at(W.rng.uniform(0, 0.5) * 1e9, lambda s=s: spawn(f"{SRC}/{s['package']}/scripts/{s['exe']}", s))
    for g, topic in zip(ghosts, ('/sim/rival_state', '/sim/rival2_state')):
        if g:
            def go(g=g, topic=topic):
                os.environ['GHOST_TOPIC'] = topic
                spawn(f'{SRC}/minicar_sim/scripts/ghost_replay.py', dict(name='ghost' + topic[-7]), [g])
            W.at(0.1e9, go)
    W.run_until(1.0)
    missing = [s['name'] for s in specs if s['name'] not in W.nodes]
    if missing:
        raise SystemExit(f'起動しなかったノード: {missing}')
    for n in W.nodes.values():
        if n.undeclared() and show:
            print('宣言されていないパラメータ', n.name, n.undeclared())
    W.nodes['vehicle_sim'].rng = np.random.default_rng(seed)

    M = R.MSG
    st = dict(truth=[], fus=None, sure=None, phase=0, laps=0, rec=0, hits=0.0, onc=0, best=0.0, lapt=[], src={}, state='', states={}, aeb=0)
    p = R.Node('scorer')
    sim = W.nodes['vehicle_sim']
    gap = [9.0, 0.0, 0.0]            # 車体 (円の並び) と壁のすき間の最小 [m] と、その時の車の位置

    def near_wall():
        if st['phase'] != 1:
            return
        c, s = math.cos(sim.yaw), math.sin(sim.yaw)
        ds = sim._nearest_walls([sim.x + c * o for o in sim.wall_offsets], [sim.y + s * o for o in sim.wall_offsets])[0] - sim.wall_r
        d = float(np.min(ds))
        if trace:
            mp = W.nodes['mppi_controller']
            rows.append((W.t / 1e9, sim.x, sim.y, sim.yaw, sim.v, sim.vy, sim.yaw_rate, sim.steer, sim.cmd_steer, *(st['fus'] or (math.nan,) * 3),
                         mp.steer_est, mp.v_cmd_prev, mp.speed_est, d, ds[0], ds[-1], sim._wall_hits, st['laps'], sim._a_lat))
        if d < gap[0]:
            gap[:] = [d, sim.x, sim.y]
    p.create_timer(0.02, near_wall)

    def truth(m):
        q = m.pose.pose
        yaw = 2 * math.atan2(q.orientation.z, q.orientation.w)
        f = st['fus']
        st['truth'].append((W.t / 1e9, q.position.x, q.position.y, yaw, m.twist.twist.linear.x,
                            *(f if f else (math.nan,) * 3), -1 if st['sure'] is None else int(st['sure'])))

    def fus(m):
        q = m.pose.pose
        st['fus'] = (q.position.x, q.position.y, 2 * math.atan2(q.orientation.z, q.orientation.w))

    def race(m):
        if m.lap_count > st['laps']:
            st['lapt'].append(round(m.last_lap_time_s, 2))
        st.update(phase=m.phase, laps=m.lap_count, rec=m.recovery_count, best=m.best_lap_time_s)
    p.create_subscription(M['nav_msgs/Odometry'], '/sim/odom_truth', truth, 10)
    p.create_subscription(M['nav_msgs/Odometry'], '/fusion/odom', fus, 10)
    p.create_subscription(M['minicar_msgs/RaceStatus'], '/race_status', race, 10)
    p.create_subscription(M['std_msgs/Float32'], '/sim/wall_hits', lambda m: st.update(hits=m.data), 10)
    p.create_subscription(M['std_msgs/Bool'], '/fusion/pose_sure', lambda m: st.update(sure=m.data), 10)
    p.create_subscription(M['minicar_msgs/DriveCommand'], '/actuator_cmd',
                          lambda m: st['src'].__setitem__(m.source, st['src'].get(m.source, 0) + 1), 10)
    run = p.create_publisher(M['std_msgs/Bool'], '/run', 10)
    W.run_until(3.0)
    run.publish(M['std_msgs/Bool'](data=True))
    while W.t < (3.0 + limit) * 1e9 and st['phase'] != M['minicar_msgs/RaceStatus'].PHASE_FINISHED:
        W.run_until(W.t / 1e9 + 0.5)

    a = np.array(st['truth'])
    if out:
        np.savetxt(out, a, delimiter=',', fmt='%.4f', header='t,x,y,yaw,v,ex,ey,eyaw,sure', comments='')
    if trace:
        np.save(trace, np.array(rows, float))
    x0, y0, w0 = a[0, 1:4]
    c, s = math.cos(w0), math.sin(w0)
    u, v = (a[:, 1] - x0) * c + (a[:, 2] - y0) * s, -(a[:, 1] - x0) * s + (a[:, 2] - y0) * c
    i = np.nonzero((u[:-1] < 0) & (u[1:] >= 0) & (np.abs(v[1:]) < 0.8))[0]
    cross = [a[k, 0] - u[k] / (u[k + 1] - u[k]) * (a[k + 1, 0] - a[k, 0]) for k in i]
    g = np.nonzero(a[:, 4] > 0.05)[0]
    t0 = a[g[0], 0] if len(g) else 0.0
    laps = [b for b in cross if b > t0 + 3]
    laps = np.diff([t0] + laps)
    e = np.hypot(a[:, 1] - a[:, 5], a[:, 2] - a[:, 6])
    mv = (np.abs(a[:, 4]) > 0.05) & np.isfinite(e)
    ok = mv & (a[:, 8] == 1)
    if show:
        for t, lv, n, m in W.log:
            print(f'{t:7.2f} {lv} {n}: {m}')
    q = lambda z: round(float(np.percentile(z, 95)) * 100, 1) if len(z) else None  # noqa: E731
    still = int((np.abs(a[a[:, 0] > t0 + 1, 4]) < 0.05).sum()) * (a[1, 0] - a[0, 0]) if len(g) else limit
    print('RESULT', json.dumps(dict(
        seed=seed, finished=st['phase'] == 3, t=round(W.t / 1e9 - 3, 1), laps=[round(float(b), 2) for b in laps], counted=st['laps'],
        wall_hits=int(st['hits']), gap_cm=round(gap[0] * 100, 1), gap_at=[round(gap[1], 1), round(gap[2], 1)], recovery=st['rec'], stopped_s=round(float(still), 1), vmax=round(float(a[:, 4].max()), 2),
        err95_cm=q(e[mv]), err95_sure_cm=q(e[ok]), errmax_cm=round(float(e[mv].max()) * 100) if mv.any() else None,
        sure=round(float(ok.sum() / max(1, mv.sum())), 2) if (a[:, 8] >= 0).any() else None,
        src=st['src']), ensure_ascii=False))


if __name__ == '__main__':
    main()
