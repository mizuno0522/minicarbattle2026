#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ひと晩の錬成 (2026-09-13 夜 → 14 朝)。sim を順に回して JSONL に残す。

  Phase A  基準の再保存      benchmark.py --baseline --repeats 3 (全 6 シナリオ)
  Phase B  耐久              qualify_nocam 相当で 30 周 × 10 本 (脱出回数/100周 と発生周)
  Phase C  安定性の掃引      構成ごとに nocam×4 / full×3 / stuck×3。null (上書きなし) を先頭に
  Phase D  報告              overnight_report.py が overnight_report.md を書く

すべて RViz なし。各 run で開始時の load average と実時間係数を記録するので、
デスクトップ (Firefox 等) の負荷で汚れた run は後から見分けられる。
yaml は run ごとに上書き→復元し、最後に必ず元に戻す (採否は朝に人が決める)。

  nohup python3 scratchpad/sweep/overnight.py > scratchpad/sweep/overnight.log 2>&1 &
  tail -f scratchpad/sweep/overnight.log
"""
import json
import os
import re
import shutil
import subprocess
import sys
import time
import traceback

WS = '/home/jetson/ros_ws'
SW = f'{WS}/scratchpad/sweep'
OUT = f'{SW}/overnight_results.jsonl'
YAML = f'{WS}/src/minicar_planning/config/planning.yaml'
YAML_BAK = f'{SW}/planning.yaml.overnight.bak'
sys.path.insert(0, f'{WS}/src/minicar_sim/scripts')
sys.path.insert(0, SW)
import benchmark            # noqa: E402  run_one / kill_stack


def apply_overrides(overrides):
    """planning.yaml に上書き (scratchpad/sweep/sim_ab.py と同じ規則)。キーは 'name' か 'section.name'。"""
    s = open(YAML, encoding='utf-8').read()
    for key, v in overrides.items():
        section, k = key.split('.', 1) if '.' in key else ('mppi_controller', key)
        a = 0 if s.startswith(f'{section}:') else s.index(f'\n{section}:') + 1
        m = re.compile(r'^[a-z_]+:\s*$', re.M).search(s, a + len(section) + 2)
        b = m.start() if m else len(s)
        sec = s[a:b]
        pat = re.compile(rf'^(\s*{re.escape(k)}:)[ \t]*[^#\n]*?[ \t]*(#[^\n]*)?$', re.M)
        if pat.search(sec):
            sec = pat.sub(lambda mm: f'{mm.group(1)} {v}' + (f'   {mm.group(2)}' if mm.group(2) else ''),
                          sec, count=1)
        else:
            sec = sec.rstrip('\n') + f'\n    {k}: {v}   # overnight override\n'
        s = s[:a] + sec + s[b:]
    open(YAML, 'w', encoding='utf-8').write(s)

BASE_ARGS = dict(fusion='true', qualify_laps='99', rviz='false')
SCEN = {
    'qualify_nocam': dict(use_lidar='true', use_camera='false', narrow_divider='true', arrow_dir='center'),
    'qualify_full':  dict(use_lidar='true', use_camera='true', narrow_divider='true', arrow_dir='center'),
    'qualify_stuck': dict(use_lidar='true', use_camera='true', narrow_divider='true', arrow_dir='center',
                          inject_stuck_at_s='18.0'),
}

# Phase C の構成。キーは mppi_controller 節、'local_planner.x' で節指定。
# 既定 (現行): ay 7.2 / w_cte 26.3 / w_head 10 / w_wall 61.6 / K 96 / N_eff 15% / smooth_window 5
CONFIGS = [
    ('C0_null',        {}),
    ('C1_ay68',        {'ay_limit': 6.8, 'local_planner.ay_limit': 6.8}),
    ('C2_ay76',        {'ay_limit': 7.6, 'local_planner.ay_limit': 7.6}),
    ('C3_wwall_x2',    {'w_wall': 123.2}),
    ('C4_wwall_half',  {'w_wall': 30.8}),
    ('C5_whead7',      {'w_head': 7.0}),
    ('C6_whead14',     {'w_head': 14.0}),
    ('C7_wcte_x15',    {'w_cte': 39.5}),
    ('C8_K64',         {'n_samples': 64}),
    ('C9_K128',        {'n_samples': 128}),
    ('C10_neff25',     {'neff_target_frac': 0.25}),
    ('C11_wdsteer88',  {'w_dsteer': 88.0}),
    ('C12_ay68_wwall2', {'ay_limit': 6.8, 'local_planner.ay_limit': 6.8, 'w_wall': 123.2}),
    ('C0_null_again',  {}),        # 夜明け側の帰無 (時間ドリフトの検出)
]
REPEATS = {'qualify_nocam': 4, 'qualify_full': 3, 'qualify_stuck': 3}
ENDURANCE_LAPS = 30
ENDURANCE_RUNS = 10


def log(msg):
    print(time.strftime('%H:%M:%S'), msg, flush=True)


def loadavg():
    return [round(x, 2) for x in os.getloadavg()]


def desktop_load():
    """Firefox などデスクトップ側の CPU% (top 1 回分)。汚染の目印。"""
    try:
        out = subprocess.run(['top', '-bn1'], capture_output=True, text=True, timeout=10).stdout
        tot = 0.0
        for line in out.splitlines()[7:]:
            f = line.split()
            if len(f) > 11 and any(k in f[11] for k in ('firefox', 'Isolated', 'Web', 'chrom', 'gnome-s')):
                tot += float(f[8])
        return round(tot, 1)
    except Exception:       # noqa: BLE001
        return None


def record(rec):
    with open(OUT, 'a') as f:
        f.write(json.dumps(rec, ensure_ascii=False) + '\n')


def stuck_laps_from_log(tag):
    """bench ログから (脱出発生時刻, その時点の周) を拾う。"""
    path = f'/tmp/bench_{tag}.log'
    if not os.path.exists(path):
        return []
    lap_t = []          # (t, lap)
    stuck_t = []
    for line in open(path, errors='ignore'):
        m = re.search(r'\[(\d+)\.\d+\].*LAP (\d+) 完了', line)
        if m:
            lap_t.append((int(m.group(1)), int(m.group(2))))
        m = re.search(r'\[(\d+)\.\d+\].*スタック検出: (\w+)', line)
        if m:
            stuck_t.append((int(m.group(1)), m.group(2)))
    out = []
    for t, kind in stuck_t:
        lap = max([l for (lt, l) in lap_t if lt <= t] or [0]) + 1
        out.append(dict(lap=lap, kind=kind))
    return out


def done_keys():
    """再開用: JSONL に既にある (phase,label,scen,i)。"""
    keys = set()
    if os.path.exists(OUT):
        for l in open(OUT):
            try:
                r = json.loads(l)
                keys.add((r.get('phase'), r.get('label'), r.get('scen'), r.get('i')))
            except Exception:       # noqa: BLE001
                pass
    return keys


def ros_daemon_restart():
    """ros2 topic pub が 20 s でタイムアウトする時は ros2 daemon が死んでいる (00:02 に実際に起きた)。"""
    for c in (['ros2', 'daemon', 'stop'], ['ros2', 'daemon', 'start']):
        try:
            subprocess.run(c, capture_output=True, timeout=30)
        except Exception:       # noqa: BLE001
            pass


def run(phase, label, scen, laps, i, overrides, timeout=None):
    if (phase, label, scen, i) in DONE:
        return None
    args = dict(BASE_ARGS)
    args.update(SCEN[scen])
    tag = f'{label}_{scen}_{i}'
    t0 = time.time()
    la0 = loadavg()
    dl0 = desktop_load()
    r = None
    for attempt in range(2):
        try:
            r = benchmark.run_one(scen, args, laps, timeout or (60 + 20 * laps), tag)
            break
        except Exception as e:      # noqa: BLE001  (subprocess.TimeoutExpired など)
            log(f'  {tag}: 例外 {type(e).__name__}: {str(e)[:80]} → daemon 再起動して{"再試行" if attempt == 0 else "諦める"}')
            benchmark.kill_stack()
            ros_daemon_restart()
            time.sleep(5)
    rec = dict(phase=phase, label=label, scen=scen, i=i, laps=laps, overrides=overrides,
               t_start=time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(t0)),
               wall_s=round(time.time() - t0, 1), loadavg_start=la0, desktop_cpu=dl0,
               stuck=stuck_laps_from_log(tag), result=r)
    record(rec)
    if r:
        log(f'  {tag}: {r["score_s"]}s lap {r["lap_time_s"]} 救済{r["rescues"]} 接触{r["contacts"]} '
            f'stuck{r.get("stuck_episodes")} min{r["min_clearance_m"]} p10 {r.get("clear_p10_m")} '
            f'body {r.get("body_clear_min_m")} err95 {r.get("ref_err_p95")} rt {r.get("rt_factor")} load {la0[0]} desk {dl0}')
    else:
        log(f'  {tag}: 計測できず (load {la0[0]} desk {dl0})')
    return r


def phase_a():
    log('=== Phase A: 基準の再保存 (全シナリオ × 3) ===')
    subprocess.run(['python3', f'{WS}/src/minicar_sim/scripts/benchmark.py', '--baseline', '--repeats', '3'],
                   cwd=WS, stdout=open(f'{SW}/overnight_phaseA.log', 'w'), stderr=subprocess.STDOUT)
    try:
        b = json.load(open(f'{WS}/scratchpad/bench_baseline.json'))
        record(dict(phase='A', label='baseline', summary=b, loadavg_start=loadavg()))
        for k, v in b.items():
            log(f'  {k}: {v.get("score_s")}s 救済{v.get("rescues")} 接触{v.get("contacts")} '
                f'p10 {v.get("clear_p10_m")} err95 {v.get("ref_err_p95")}')
    except Exception:       # noqa: BLE001
        log('  基準の読込に失敗\n' + traceback.format_exc())


def phase_b():
    log(f'=== Phase B: 耐久 {ENDURANCE_LAPS} 周 × {ENDURANCE_RUNS} 本 (nocam・RViz なし) ===')
    for i in range(ENDURANCE_RUNS):
        run('B', 'endurance', 'qualify_nocam', ENDURANCE_LAPS, i, {}, timeout=ENDURANCE_LAPS * 20 + 60)


def phase_c():
    log('=== Phase C: 安定性の掃引 ===')
    for label, ov in CONFIGS:
        shutil.copy(YAML_BAK, YAML)
        if ov:
            apply_overrides(ov)
        log(f'--- {label}: {ov}')
        try:
            for scen, n in REPEATS.items():
                for i in range(n):
                    run('C', label, scen, 3, i, ov)
        finally:
            shutil.copy(YAML_BAK, YAML)


DONE = set()


def main():
    resume = '--resume' in sys.argv
    global DONE
    if resume:
        DONE = done_keys()
        log(f'再開モード: 済み {len(DONE)} 件をスキップ (Phase A/B は再実行しない)')
    else:
        shutil.copy(YAML, YAML_BAK)
    log(f'開始。yaml のバックアップ: {YAML_BAK}。結果: {OUT}')
    log(f'load {loadavg()} desktop cpu {desktop_load()}%')
    ros_daemon_restart()
    try:
        if not resume:
            phase_a()
            phase_b()
        phase_c()
    finally:
        shutil.copy(YAML_BAK, YAML)
        benchmark.kill_stack()
        log('yaml を復元した')
    subprocess.run(['python3', f'{SW}/overnight_report.py'], cwd=WS)
    log('ALL_OVERNIGHT_DONE')


if __name__ == '__main__':
    main()
