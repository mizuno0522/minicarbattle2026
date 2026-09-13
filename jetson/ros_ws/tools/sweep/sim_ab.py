#!/usr/bin/env python3
"""sim A/B: planning.yaml の mppi_controller 節を上書きして benchmark.py を回す。
使い方: sim_ab.py <label> '<json overrides>' [--repeats N] [--only scenario]
結果: scratchpad/sweep/sim/<label>.json (summary + runs)
"""
import sys, os, re, json, shutil, subprocess, argparse
WS = '/home/jetson/ros_ws'
YAML = f'{WS}/src/minicar_planning/config/planning.yaml'
OUT = f'{WS}/scratchpad/sweep/sim'
os.makedirs(OUT, exist_ok=True)

def apply(overrides):
    """キーは 'name' (mppi_controller 節) か 'section.name' (例 local_planner.ay_limit)。"""
    s = open(YAML, encoding='utf-8').read()
    for key, v in overrides.items():
        section, k = key.split('.', 1) if '.' in key else ('mppi_controller', key)
        a = 0 if s.startswith(f'{section}:') else s.index(f'\n{section}:') + 1
        m = re.compile(r'^[a-z_]+:\s*$', re.M).search(s, a + len(section) + 2)
        b = m.start() if m else len(s)
        sec = s[a:b]
        # 値だけ差し替え、行末コメントは空白つきで残す ('7.2# ...' は文字列になる)
        pat = re.compile(rf'^(\s*{re.escape(k)}:)[ \t]*[^#\n]*?[ \t]*(#[^\n]*)?$', re.M)
        if pat.search(sec):
            sec = pat.sub(lambda mm: f'{mm.group(1)} {v}' + (f'   {mm.group(2)}' if mm.group(2) else ''),
                          sec, count=1)
        else:
            sec = sec.rstrip('\n') + f'\n    {k}: {v}   # sim_ab override\n'
        s = s[:a] + sec + s[b:]
    open(YAML, 'w', encoding='utf-8').write(s)

ap = argparse.ArgumentParser()
ap.add_argument('label'); ap.add_argument('overrides')
ap.add_argument('--repeats', type=int, default=2)
ap.add_argument('--only', default='qualify_nocam')
a = ap.parse_args()
ov = json.loads(a.overrides)
bak = f'{OUT}/planning.yaml.bak'
shutil.copy(YAML, bak)
try:
    apply(ov)
    print(f'### {a.label}: {ov}', flush=True)
    log = open(f'{OUT}/{a.label}.log', 'w')
    subprocess.run(['python3', f'{WS}/src/minicar_sim/scripts/benchmark.py',
                    '--only', a.only, '--repeats', str(a.repeats)],
                   stdout=log, stderr=subprocess.STDOUT, cwd=WS)
    log.close()
    runs = []
    for i in range(a.repeats):
        f = f'/tmp/bench_{a.only}_{i}.json'
        runs.append(json.load(open(f)) if os.path.exists(f) else None)
    summ = json.load(open(f'{WS}/scratchpad/bench_results.json')).get(a.only)
    json.dump(dict(label=a.label, overrides=ov, summary=summ, runs=runs),
              open(f'{OUT}/{a.label}.json', 'w'), ensure_ascii=False, indent=1)
    for i, r in enumerate(runs):
        if r:
            print(f"  run{i}: {r['score_s']}s lap {r['lap_time_s']} 救済{r['rescues']} "
                  f"接触{r['contacts']} min{r['min_clearance_m']} p10 {r.get('clear_p10_m')} "
                  f"<0.15 {r.get('low_clear_s')}s jit {r.get('steer_jitter')} "
                  f"yr {r.get('yawrate_jitter')} err95 {r.get('ref_err_p95')}", flush=True)
        else:
            print(f'  run{i}: 計測できず', flush=True)
finally:
    shutil.copy(bak, YAML)
