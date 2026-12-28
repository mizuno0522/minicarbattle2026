#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G0 の夜間キュー (2026-09-25 夜)。参照線の候補を同一条件で交互に回す。
ジョブは scratchpad/sweep/g0_jobs.json (毎回読み直すので走行中に追記できる)。
結果は scratchpad/sweep/g0_results.jsonl。済みの (phase,label,scen,i) は飛ばす。
stop ファイル (scratchpad/sweep/g0_stop) が在れば止まる。
"""
import json
import subprocess, os, shutil, sys, time
WS = '/home/mizuno/minicarbattle2026/jetson/ros_ws'
sys.path.insert(0, f'{WS}/src/minicar_sim/scripts')
sys.path.insert(0, f'{WS}/tools/sweep')
import overnight as ov
ov.WS = WS
ov.SW = f'{WS}/scratchpad/sweep'
ov.OUT = f'{ov.SW}/g0_results.jsonl'
ov.YAML = f'{WS}/src/minicar_planning/config/planning.yaml'
ov.YAML_BAK = f'{ov.SW}/planning.yaml.g0.bak'
ov.SCEN['qualify_tof'] = dict(use_lidar='false', range_sensors='all', use_camera='true', narrow_divider='true', arrow_dir='center')
ov.SCEN['qualify_outer'] = dict(use_lidar='true', use_camera='true', narrow_divider='true', arrow_dir='center', use_shortcut='false')
ov.SCEN['final_gate'] = dict(use_lidar='true', use_camera='true', narrow_divider='true', arrow_dir='random')
ov.SCEN['nocam_pp'] = dict(use_lidar='true', use_camera='false', narrow_divider='true', arrow_dir='center', use_mppi='false')
SIM_YAML = f'{WS}/src/minicar_sim/config/sim.yaml'
SIM_BAK = f'{ov.SW}/sim.yaml.g0.bak'
ROUTE = f'{WS}/src/minicar_planning/config/route.yaml'
ROUTE_BAK = f'{ov.SW}/route.yaml.g0.bak'
ROUTE_ATK = f'{WS}/src/minicar_planning/config/route_attack.yaml'
ROUTE_ATK_BAK = f'{ov.SW}/route_attack.yaml.g0.bak'
ATK_YAML = f'{WS}/src/minicar_planning/config/planning_attack.yaml'
ATK_BAK = f'{ov.SW}/planning_attack.yaml.g0.bak'
JOBS = f'{ov.SW}/g0_jobs.json'
STOP = f'{ov.SW}/g0_stop'
log = ov.log

def main():
    if not os.path.exists(ROUTE_BAK):
        shutil.copy(ROUTE, ROUTE_BAK)
    if not os.path.exists(ROUTE_ATK_BAK):
        shutil.copy(ROUTE_ATK, ROUTE_ATK_BAK)
    if not os.path.exists(ATK_BAK):
        shutil.copy(ATK_YAML, ATK_BAK)
    if not os.path.exists(ov.YAML_BAK):
        shutil.copy(ov.YAML, ov.YAML_BAK)
    if not os.path.exists(SIM_BAK):
        shutil.copy(SIM_YAML, SIM_BAK)
    idle = 0
    try:
        while not os.path.exists(STOP):
            ov.DONE = ov.done_keys()
            jobs = json.load(open(JOBS))
            todo = [j for j in jobs if (j['phase'], j['label'], j['scen'], j['i']) not in ov.DONE]
            if not todo:
                idle += 1
                if idle == 1:
                    log('キューが空。60 s ごとに g0_jobs.json を見直す')
                time.sleep(60)
                continue
            idle = 0
            j = todo[0]
            shutil.copy(j['route'] if j.get('route') else ROUTE_BAK, ROUTE)
            # attack は route_file=route_attack.yaml を読むので、候補の線は両方に入れる (元は bak から戻す)
            shutil.copy(j['route'] if j.get('route') else ROUTE_ATK_BAK, ROUTE_ATK)
            shutil.copy(ov.YAML_BAK, ov.YAML)
            if j.get('overrides'):
                ov.apply_overrides(j['overrides'])
            # attack の overlay に上書き (decel など overlay が持つ値は planning.yaml への上書きでは効かない)
            shutil.copy(ATK_BAK, ATK_YAML)
            if j.get('attack_overrides'):
                y = ov.YAML
                ov.YAML = ATK_YAML
                try:
                    ov.apply_overrides(j['attack_overrides'])
                finally:
                    ov.YAML = y
            shutil.copy(SIM_BAK, SIM_YAML)
            if j.get('sim_overrides'):          # sim.yaml の上書き (キーは 'vehicle_sim.x')
                y = ov.YAML
                ov.YAML = SIM_YAML
                try:
                    ov.apply_overrides(j['sim_overrides'])
                finally:
                    ov.YAML = y
            laps = j.get('laps', 3)
            log(f"--- {j['phase']} {j['label']} {j['scen']} laps {laps} i {j['i']} route {os.path.basename(j.get('route') or 'current')}")
            base_args = dict(ov.BASE_ARGS)
            ov.BASE_ARGS = dict(base_args, **(j.get('launch_args') or {}))
            envs = j.get('env') or {}
            for k, v in envs.items():
                os.environ[k] = str(v)
            # CPU 負荷の注入 (#42 と同じ 1 スレッドのループ × N)。Jetson 相当の solve 時間を PC で作る
            loads = []
            pre = ['taskset', '-c', str(j['load_cores'])] if j.get('load_cores') else []
            for _ in range(int(j.get('cpu_load') or 0)):
                loads.append(subprocess.Popen(pre + ['python3', '-c', 'while True: pass']))
            # 第 2 群の負荷 (例: 制御コアだけに 1 本乗せて solve を遅くする)
            if j.get('cpu_load2'):
                pre2 = ['taskset', '-c', str(j['load_cores2'])] if j.get('load_cores2') else []
                for _ in range(int(j['cpu_load2'])):
                    loads.append(subprocess.Popen(pre2 + ['python3', '-c', 'while True: pass']))
            # 起動 12 s 後に pin_cores.py でコア分割を当てる (Jetson 側の P40 と同じ手順)
            if j.get('pin'):
                loads.append(subprocess.Popen(
                    ['bash', '-c', f"sleep 12; PYTHONNOUSERSITE=1 python3 {WS}/tools/pin_cores.py {j['pin']}"]))
            try:
                ov.run(j['phase'], j['label'], j['scen'], laps, j['i'], j.get('overrides') or {},
                       timeout=j.get('timeout') or (60 + 20 * laps))
            except Exception as e:      # noqa: BLE001  (未知の scen など。キューは止めない)
                log(f"  {j['label']}: 例外 {type(e).__name__}: {str(e)[:80]} → 記録して次へ")
                ov.record(dict(phase=j['phase'], label=j['label'], scen=j['scen'], i=j['i'], laps=laps,
                               overrides=j.get('overrides') or {}, result=None, error=str(e)[:200]))
            finally:
                for lp in loads:
                    lp.kill()
                ov.BASE_ARGS = base_args
                for k in envs:
                    os.environ.pop(k, None)
    finally:
        shutil.copy(ROUTE_BAK, ROUTE)
        shutil.copy(ROUTE_ATK_BAK, ROUTE_ATK)
        shutil.copy(ATK_BAK, ATK_YAML)
        shutil.copy(ov.YAML_BAK, ov.YAML)
        shutil.copy(SIM_BAK, SIM_YAML)
        log('route.yaml / planning.yaml / sim.yaml を元に戻した')

if __name__ == '__main__':
    main()
