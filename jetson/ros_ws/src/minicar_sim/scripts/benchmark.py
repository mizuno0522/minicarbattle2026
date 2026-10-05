#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
シナリオ一括走行ベンチマーク。

  python3 benchmark.py                       # 全シナリオ
  python3 benchmark.py --only qualify_full    # 1 つだけ
  python3 benchmark.py --baseline             # 結果を基準として保存
  python3 benchmark.py --compare              # 保存した基準と比べる

やること: config/scenarios.yaml のシナリオを順に起動 → bench_eval.py で
採点 → 反復の中央値でまとめる → 基準との差分を出す。

なぜ必要か:
  これまでは走行のたびに手でコマンドを組み、目視とログの grep で
  判断していた。それだと「直したつもりが別の条件を壊した」のを
  見落とす。センサ構成を落とした条件まで含めて毎回同じ手順で回し、
  基準との差分で見るようにする。

採点はレギュレーション基準 (bench_eval.py):
  予選成績 = タイム + 5秒 x 手動復帰(3秒以上のスタック)
"""

import argparse
import json
import os
import statistics
import subprocess
import time

import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
# src/minicar_sim/scripts → ワークスペース直下
WS = os.path.normpath(os.path.join(HERE, '..', '..', '..'))
SCEN = os.path.join(HERE, '..', 'config', 'scenarios.yaml')
BASELINE = os.path.join(WS, 'scratchpad', 'bench_baseline.json')
RESULTS = os.path.join(WS, 'scratchpad', 'bench_results.json')


def _ancestor_pids():
    """自分から init までの PID を辿る (kill_stack の巻き添え防止)。"""
    pids, pid = [], os.getpid()
    while pid > 1 and len(pids) < 32:
        pids.append(pid)
        try:
            with open(f'/proc/{pid}/stat') as f:
                # comm に空白や ')' が入りうるので最後の ')' で切る
                pid = int(f.read().rsplit(')', 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            break
    return pids


def kill_stack():
    """
    前回の残骸を必ず殺してから測る。

    ★ install 経由 (lib/minicar_*) だけでなく、src/minicar_*/scripts を
    直接叩いて起動したノードも拾うこと。手で `python3 src/minicar_sim/
    scripts/vehicle_sim.py` を動かした残骸が生き残っていると、CPU を
    食い続けて**全シナリオの計測が静かに悪化する**
    (実際に 1 時間半生き残った vehicle_sim が全結果を汚した)。
    sim は実時間追従なので、CPU が足りないと制御周期が延びてラップが伸びる。
    """
    # 自分自身 (src/minicar_sim/scripts/benchmark.py) も 3 番目のパターンに
    # 一致してしまうので、**祖先プロセスを全部**除外する。
    # 自 PID と親だけでは足りない: シェルスクリプトや `bash -c` 越しに
    # 起動すると、そのラッパーのコマンド行にも benchmark.py のパスが載る
    # ので、祖父が殺されてベンチが冒頭で黙って死ぬ (実際に踏んだ)。
    # ✎ 2026-10-05: 名前だけで探すと、同じ PC の別のワークスペース (~/jetracer/jetracer_sim) の同名の sim
    # (minicar_sim の vehicle_sim・ros2 launch minicar_sim) まで kill -9 していた。このワークスペースのものだけを選ぶ
    skip = ' '.join(f"-e '^{p}$'" for p in _ancestor_pids())
    own = os.path.join(WS, 'tools', 'own_stack_pids.sh')
    subprocess.run(
        f"pids=$('{own}' 'lib/[m]inicar|bin/ros2 launch [m]inicar|[s]rc/minicar_[a-z]*/scripts/.*\\.py'); "
        f"pids=$(echo \"$pids\" | grep -v {skip}); "
        "[ -n \"$pids\" ] && kill -9 $pids; exit 0",
        shell=True, capture_output=True)
    time.sleep(2.0)


def run_one(name, args, laps, timeout, tag):
    """1 本走らせて計測結果を返す。失敗したら None。"""
    out = f'/tmp/bench_{tag}.json'
    if os.path.exists(out):
        os.remove(out)
    kill_stack()
    launch = ['ros2', 'launch', 'minicar_sim', 'sim.launch.py'] + \
             [f'{k}:={v}' for k, v in args.items()]
    logf = open(f'/tmp/bench_{tag}.log', 'w')
    proc = subprocess.Popen(launch, stdout=logf, stderr=subprocess.STDOUT)
    try:
        time.sleep(12.0)
        # /run を 1 回だけ投げると、race_manager がまだ購読していない
        # タイミングに当たって「車が一度も動かないまま計測終了」になる。
        # 実際に起きたので、間を空けて 2 回投げる (再アームは無害)。
        for _ in range(2):
            subprocess.run(['ros2', 'topic', 'pub', '--times', '6', '--rate', '2',
                            '/run', 'std_msgs/Bool', 'data: true'],
                           capture_output=True, timeout=30)
            time.sleep(1.0)
        cmd = ['python3', os.path.join(HERE, 'bench_eval.py'),
               '--laps', str(laps), '--timeout', str(timeout), '--out', out]
        if args.get('narrow_divider', 'true') == 'false':
            cmd.append('--no-divider')
        if args.get('use_shortcut', 'true') == 'false':
            cmd.append('--no-shortcut')
        if args.get('profile', 'safe') == 'attack':      # 周回計数は profile の参照線の実長で
            cmd += ['--route-file', 'route_attack.yaml']
        env = dict(os.environ)
        if args.get('vehicle', 'm05') == 'tt02':         # 車体の輪郭 (body_clear) を TT-02 の寸法で
            env['MINICAR_BODY_DISCS'] = '0.11;0.0,0.13,0.26'   # vehicle_tt02.yaml の wall_disc_* と同じ
        subprocess.run(cmd, capture_output=True, timeout=timeout + 90, env=env)
    except subprocess.TimeoutExpired:
        pass
    finally:
        subprocess.run(['ros2', 'topic', 'pub', '-1', '/run',
                        'std_msgs/Bool', 'data: false'], capture_output=True,
                       timeout=20)
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
        logf.close()
        kill_stack()
    if not os.path.exists(out):
        return None
    with open(out) as f:
        return json.load(f)


def summarize(runs):
    """反復の中央値でまとめる (外れ値に引っ張られないため)。"""
    ok = [r for r in runs if r]
    if not ok:
        return None
    def med(key, default=None):
        vals = [r[key] for r in ok if r.get(key) is not None]
        return round(statistics.median(vals), 3) if vals else default
    return dict(
        n=len(ok),
        completed=sum(1 for r in ok if r['completed']),
        score_s=med('score_s'),
        total_time_s=med('total_time_s'),
        lap_time_s=med('lap_time_s'),
        rescues=med('rescues'),
        contacts=med('contacts'),
        min_clearance_m=med('min_clearance_m'),
        clear_p10_m=med('clear_p10_m'),
        low_clear_s=med('low_clear_s'),
        steer_jitter=med('steer_jitter'),
        yawrate_jitter=med('yawrate_jitter'),
        ref_err_p95=med('ref_err_p95'),
        wrong_way_s=med('wrong_way_s'),
        ref_err_mean=med('ref_err_mean'),
        on_mu_low=med('on_mu_low'),
        straddle=med('straddle'),
        plan_valid=med('plan_valid'),
        data_health=med('data_health'),
        body_clear_min_m=med('body_clear_min_m'),
        body_clear_p10_m=med('body_clear_p10_m'),
        body_contacts=med('body_contacts'),
        mppi_solve_p95_ms=med('mppi_solve_p95_ms'),
        lap_len_m=med('lap_len_m'),
        lap_len_src=next((r.get('lap_len_src') for r in ok if r.get('lap_len_src')), None),
    )


def fmt_row(name, s):
    if s is None:
        return f'{name:16s}  走行失敗'
    score = f'{s["score_s"]:6.1f}s' if s['score_s'] is not None else '   --  '
    return (f'{name:16s} {s["completed"]}/{s["n"]}完走  成績{score}  '
            f'{s["lap_time_s"]:5.1f}s/周  救済{int(s["rescues"])}  '
            f'接触{int(s["contacts"])}  壁{s["min_clearance_m"]:.2f}m  '
            f'誤差{s["ref_err_mean"]:.3f}m  計画{s["plan_valid"]:.2f}'
            + (f'  p10壁{s["clear_p10_m"]:.2f}m  <0.15m {s["low_clear_s"]:.1f}s'
               f'  舵jit{s["steer_jitter"]:.3f}  ヨーjit{s["yawrate_jitter"]:.3f}'
               f'  誤差p95 {s["ref_err_p95"]:.3f}m'
               if s.get('clear_p10_m') is not None else ''))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', default='')
    ap.add_argument('--repeats', type=int, default=0, help='定義を上書き')
    ap.add_argument('--baseline', action='store_true', help='結果を基準として保存')
    ap.add_argument('--compare', action='store_true', help='基準と比較する')
    a = ap.parse_args()

    with open(SCEN) as f:
        cfg = yaml.safe_load(f)
    d = cfg.get('defaults', {})
    scenarios = cfg['scenarios']
    if a.only:
        scenarios = [s for s in scenarios if s['name'] == a.only]
        if not scenarios:
            print(f'シナリオ {a.only} がありません')
            return

    results = {}
    print('=== ベンチマーク開始 ===', flush=True)
    for sc in scenarios:
        name = sc['name']
        args = dict(d.get('args', {}))
        args.update(sc.get('args', {}))
        laps = sc.get('laps', d.get('laps', 3))
        timeout = sc.get('timeout', d.get('timeout', 200))
        reps = a.repeats or sc.get('repeats', d.get('repeats', 2))
        print(f'\n▶ {name}: {sc.get("desc", "")} ({reps} 回)', flush=True)
        runs = []
        for i in range(reps):
            r = run_one(name, args, laps, timeout, f'{name}_{i}')
            runs.append(r)
            if r:
                print(f'   {i+1}: 成績 {r["score_s"]}s  '
                      f'{r["lap_time_s"]}s/周  救済{r["rescues"]}  '
                      f'接触{r["contacts"]}  完走={r["completed"]}', flush=True)
            else:
                print(f'   {i+1}: 計測できず', flush=True)
        results[name] = summarize(runs)

    print('\n=== まとめ ===')
    for name, s in results.items():
        print(fmt_row(name, s))

    with open(RESULTS, 'w') as f:
        json.dump(results, f, ensure_ascii=False, indent=2)
    print(f'\n結果: {RESULTS}')

    if a.baseline:
        with open(BASELINE, 'w') as f:
            json.dump(results, f, ensure_ascii=False, indent=2)
        print(f'基準として保存: {BASELINE}')
    elif a.compare and os.path.exists(BASELINE):
        with open(BASELINE) as f:
            base = json.load(f)
        print('\n=== 基準との差分 (マイナスが改善) ===')
        for name, s in results.items():
            b = base.get(name)
            if not s or not b:
                continue
            for key, unit, better_low in (('score_s', 's', True),
                                          ('lap_time_s', 's/周', True),
                                          ('contacts', '回', True),
                                          ('ref_err_mean', 'm', True)):
                if s.get(key) is None or b.get(key) is None:
                    continue
                dv = s[key] - b[key]
                if abs(dv) < 1e-9:
                    continue
                mark = '改善' if (dv < 0) == better_low else '悪化'
                print(f'  {name:16s} {key:14s} {b[key]:8.3f} → {s[key]:8.3f} '
                      f'({dv:+.3f}{unit}) {mark}')


if __name__ == '__main__':
    main()
