#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""「1 周 8 秒」を目指す速度の掃引 (2026-09-26 夜 → 27 朝)。overnight.py の部品を使い回す。

  python3 tools/sweep/sub8.py X <label> [scen] [reps] file:section.key=val ...

  file は planning / control / sim / fusion / perception と profile の差分 (planning_attack など)。
  ★ profile:=safe (既定) では *_safe.yaml が最後に重なり、planning.yaml 等への上書きを打ち消す。
  参照線の差し替えは route:file=<yaml>。例: sim:vehicle_sim.max_speed_mps=5.0
  run ごとに 3 つの yaml をバックアップから戻してから上書きし、最後に必ず戻す。
  各 run で地上真値の速度トレースを scratchpad/sub8/trace_<tag>.csv に残す。
結果は scratchpad/sweep/sub8_results.jsonl。済みの (phase,label,scen,i) は飛ばす。
"""
import os
import re
import shutil
import signal
import subprocess
import sys
import time

WS = '/home/jetson/ros_ws'
sys.path.insert(0, f'{WS}/tools/sweep')
import overnight as ov      # noqa: E402

# 同じ LAN の別の機械 (PC) の sim と ROS 2 のトピックが混ざる (2026-09-27 に実際に起きた:
# 2 つの /sim/time が混ざって周回が巻き戻り、rt 0.2)。専用のドメインに隔離する。
os.environ.setdefault('ROS_DOMAIN_ID', '42')

ov.OUT = f'{ov.SW}/sub8_results.jsonl'
TRACE_DIR = f'{WS}/scratchpad/sub8'
FILES = {
    'planning': f'{WS}/src/minicar_planning/config/planning.yaml',
    'control': f'{WS}/src/minicar_control/config/control.yaml',
    'sim': f'{WS}/src/minicar_sim/config/sim.yaml',
    'route': f'{WS}/src/minicar_planning/config/route.yaml',
    'fusion': f'{WS}/src/minicar_fusion/config/fusion.yaml',
    'perception': f'{WS}/src/minicar_perception/config/perception.yaml',
    'behavior': f'{WS}/src/minicar_behavior/config/behavior.yaml',
    # profile の差分 (main 7fe4483〜)。launch が最後に重ねるので、safe/attack の値は planning.yaml 等の上書きより勝つ
    'planning_safe': f'{WS}/src/minicar_planning/config/planning_safe.yaml',
    'planning_attack': f'{WS}/src/minicar_planning/config/planning_attack.yaml',
    'control_safe': f'{WS}/src/minicar_control/config/control_safe.yaml',
    'control_attack': f'{WS}/src/minicar_control/config/control_attack.yaml',
    'fusion_safe': f'{WS}/src/minicar_fusion/config/fusion_safe.yaml',
    'fusion_attack': f'{WS}/src/minicar_fusion/config/fusion_attack.yaml',
}
BAK = {k: f'{ov.SW}/{os.path.basename(p)}.sub8.bak' for k, p in FILES.items()}
DIV = dict(use_lidar='true', narrow_divider='true', arrow_dir='center')
ov.SCEN.update({
    'qualify_tof': dict(DIV, use_lidar='false', range_sensors='all', use_camera='true'),
    'final_gate': dict(DIV, use_camera='true', arrow_dir='random'),      # night2.py と同じ
})
# 障害物の試験 (Jetson 1 台構成): コース中心を一定速度で走る仮想他車。LiDAR にだけ写す
ov.SCEN['qualify_opp'] = dict(DIV, use_camera='false', spawn_opponent='true')
for _k in list(ov.SCEN):                 # 二段の刻み (profile:=attack、planning_attack.yaml を上乗せ)
    ov.SCEN[_k + '_atk'] = dict(ov.SCEN[_k], profile='attack')
log = ov.log


def backup():
    for k, p in FILES.items():
        if not os.path.exists(BAK[k]):
            shutil.copy(p, BAK[k])


def restore():
    for k, p in FILES.items():
        shutil.copy(BAK[k], p)


def set_key(path, key, v):
    """overnight.apply_overrides と同じ規則 (section.key、行末コメントは保持) を任意の yaml に。"""
    s = open(path, encoding='utf-8').read()
    section, k = key.split('.', 1)
    a = 0 if s.startswith(f'{section}:') else s.index(f'\n{section}:') + 1
    m = re.compile(r'^[a-z_]+:\s*$', re.M).search(s, a + len(section) + 2)
    b = m.start() if m else len(s)
    sec = s[a:b]
    pat = re.compile(rf'^(\s*{re.escape(k)}:)[ \t]*[^#\n]*?[ \t]*(#[^\n]*)?$', re.M)
    if pat.search(sec):
        sec = pat.sub(lambda mm: f'{mm.group(1)} {v}' + (f'   {mm.group(2)}' if mm.group(2) else ''), sec, count=1)
    else:
        sec = sec.rstrip('\n') + f'\n    {k}: {v}   # sub8 override\n'
    s = s[:a] + sec + s[b:]
    open(path, 'w', encoding='utf-8').write(s)


def apply(o):
    restore()
    for fk, v in o.items():
        f, key = fk.split(':', 1)
        if f == 'route':            # route:file=<path> で参照線を丸ごと差し替え
            shutil.copy(v, FILES['route'])
        else:
            set_key(FILES[f], key, v)


# コア分割 (tools/pin_cores.py・night2.py と同じ規則)。SUB8_PIN=1 で、起動 9 秒後 (走り出す前) に taskset を当てる
PIN_RULES = (('mppi_controller', '5'), ('cmd_arbiter', '5'),
             ('vehicle_sim', '3,4'), ('sim_viz', '3,4'), ('bench_eval', '3,4'))
PIN_REST = '0-2'


def _apply_pinning():
    out = subprocess.run(['pgrep', '-af', 'python3'], capture_output=True, text=True).stdout
    n = 0
    for line in out.splitlines():
        pid, _, cmd = line.partition(' ')
        if 'ros_ws' not in cmd and '/opt/ros' not in cmd:
            continue
        if 'sub8' in cmd or 'benchmark' in cmd or 'ros2 launch' in cmd or 'ros2 topic' in cmd:
            continue
        cores = next((c for key, c in PIN_RULES if key in cmd), PIN_REST)
        subprocess.run(['taskset', '-a', '-cp', cores, pid], capture_output=True)
        n += 1
    log(f'  コア割り当てを {n} プロセスに適用')


def run(phase, label, scen, laps, i, o, trace=True, timeout=None):
    if (phase, label, scen, i) in ov.DONE:
        return None
    apply(o)
    tag = f'{label}_{scen}_{i}'
    rec = None
    if trace:
        rec = subprocess.Popen(['python3', f'{WS}/tools/sweep/speed_trace.py', f'{TRACE_DIR}/trace_{tag}.csv'],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if os.environ.get('SUB8_PIN') == '1':
        import threading
        threading.Timer(9.0, _apply_pinning).start()
    try:
        return ov.run(phase, label, scen, laps, i, o, timeout=timeout)
    finally:
        if rec:
            rec.send_signal(signal.SIGTERM)
            try:
                rec.wait(timeout=5)
            except subprocess.TimeoutExpired:
                rec.kill()
        restore()


def main():
    os.makedirs(TRACE_DIR, exist_ok=True)
    backup()
    ov.DONE = ov.done_keys()
    try:
        if sys.argv[1] == 'X':
            label = sys.argv[2]
            scen = sys.argv[3] if len(sys.argv) > 3 and ':' not in sys.argv[3] else 'qualify_nocam'
            rest = [a for a in sys.argv[3:] if '=' in a]
            nums = [a for a in sys.argv[3:] if a.isdigit()]
            reps = int(nums[0]) if nums else 3
            o = dict(a.split('=', 1) for a in rest)
            phase = os.environ.get('SUB8_PHASE', 'X')
            laps = int(os.environ.get('SUB8_LAPS', '3'))      # 耐久は SUB8_LAPS=30
            i0 = int(os.environ.get('SUB8_I0', '0'))       # 交互に 1 本ずつ回すときの通し番号
            for i in range(i0, i0 + reps):
                run(phase, label, scen, laps, i, o, timeout=(60 + 20 * laps))
    finally:
        restore()
        log('SUB8_DONE')


if __name__ == '__main__':
    main()
