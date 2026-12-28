#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""予選 ⑤仕切りあり の再評価 (2026-09-18 夜 → 19 朝)。overnight.py の部品を使い回す。

  python3 tools/sweep/night2.py A   基準の再保存 (全 6 シナリオ × 3、⑤仕切りあり)
  python3 tools/sweep/night2.py N   ⑤レーン幅の感度 (0.70 / 0.65 / 0.60 m) と PP との A/B
  python3 tools/sweep/night2.py S   ⑤の中でスタック注入 (位置指定)
  python3 tools/sweep/night2.py B   耐久 30 周 × (地図どおり 5 本 + レーン 0.65 m 5 本)
  python3 tools/sweep/night2.py C   パラメータ掃引 (地図どおり / レーン 0.65 m / ⑤内スタック)
  python3 tools/sweep/night2.py X <label> key=val ...   追加の 1 構成 (C と同じ組)

レーン幅と注入位置は環境変数 (MINICAR_NARROW_LANE_M / MINICAR_STUCK_AT_XY) で
vehicle_sim と bench_eval の両方へ渡る。地図 (route.yaml) は変えない。
結果は scratchpad/sweep/night2_results.jsonl。済みの (phase,label,scen,i) は飛ばすので再実行で再開できる。
"""
import os
import shutil
import subprocess
import sys
import json

WS = '/home/jetson/ros_ws'
sys.path.insert(0, f'{WS}/tools/sweep')
import overnight as ov      # noqa: E402

ov.OUT = f'{ov.SW}/night2_results.jsonl'
ov.YAML_BAK = f'{ov.SW}/planning.yaml.night2.bak'
DIV = dict(use_lidar='true', narrow_divider='true', arrow_dir='center')
ov.SCEN.update({
    'qualify_tof':   dict(DIV, use_lidar='false', range_sensors='all', use_camera='true'),
    'nocam_pp':      dict(DIV, use_camera='false', use_mppi='false'),
})
STUCK_XY = '4.20,5.75,15.0'      # ⑤外側レーンの中ほど、2 周目 (9/19 の寸法較正後の座標)
log = ov.log


def run(phase, label, scen, laps, i, overrides, lane=None, stuck_xy=None, timeout=None, geom=None, plate=None):
    for k, v in (('MINICAR_NARROW_LANE_M', lane), ('MINICAR_STUCK_AT_XY', stuck_xy),
                 ('MINICAR_GEOM', json.dumps(geom) if geom else None), ('MINICAR_PLATE_DXY', plate)):
        if v:
            os.environ[k] = str(v)
        else:
            os.environ.pop(k, None)
    return ov.run(phase, label, scen, laps, i, overrides, timeout=timeout)


def phase_a():
    os.environ.pop('MINICAR_NARROW_LANE_M', None)
    os.environ.pop('MINICAR_STUCK_AT_XY', None)
    ov.phase_a()


def phase_n():
    log('=== Phase N: ⑤レーン幅の感度 ===')
    for lane in ('0.70', '0.65', '0.60'):
        for scen, n in (('qualify_nocam', 4), ('qualify_tof', 3), ('qualify_full', 3)):
            for i in range(n):
                run('N', f'lane{lane}', scen, 3, i, {}, lane=lane)
    log('--- Pure Pursuit (use_mppi:=false) との A/B')
    for lane in (None, '0.65'):
        for i in range(3):
            run('N', f'pp_lane{lane or "map"}', 'nocam_pp', 3, i, {}, lane=lane)


def phase_s():
    log('=== Phase S: ⑤の中でスタック注入 ===')
    for lane in (None, '0.65'):
        for i in range(5):
            run('S', f'stuck5_lane{lane or "map"}', 'qualify_nocam', 3, i, {}, lane=lane, stuck_xy=STUCK_XY)


def phase_b():
    log('=== Phase B: 耐久 30 周 ===')
    for lane in (None, '0.65'):
        for i in range(5):
            run('B', f'endurance_lane{lane or "map"}', 'qualify_nocam', 30, i, {}, lane=lane,
                timeout=30 * 20 + 60)


def config_set(label, o):
    shutil.copy(ov.YAML_BAK, ov.YAML)
    if o:
        ov.apply_overrides(o)
    log(f'--- {label}: {o}')
    try:
        for i in range(3):
            run('C', label, 'qualify_nocam', 3, i, o)
        for i in range(3):
            run('C', label + '@lane0.65', 'qualify_nocam', 3, i, o, lane='0.65')
        for i in range(2):
            run('C', label + '@stuck5', 'qualify_nocam', 3, i, o, lane='0.65', stuck_xy=STUCK_XY)
    finally:
        shutil.copy(ov.YAML_BAK, ov.YAML)


CTRL = f'{WS}/src/minicar_control/config/control.yaml'
CTRL_BAK = f'{ov.SW}/control.yaml.night2.bak'
STUCK_ENTRY = '4.85,5.75,15.0'   # ⑤レーンの入口すぐ (仕切りの先端の横)


def phase_d(reps=3):
    """狭所での脱出動作 (recovery_controller.narrow_width_m) の A/B。off/on を交互に回す。"""
    log('=== Phase D: 狭所の脱出動作 A/B ===')
    if not os.path.exists(CTRL_BAK):
        shutil.copy(CTRL, CTRL_BAK)
    base = open(CTRL_BAK, encoding='utf-8').read()
    key = 'recovery_controller:\n  ros__parameters:\n'
    assert base.count(key) == 1
    try:
        for i in range(reps):
            for arm in ('off', 'on'):
                txt = base if arm == 'off' else base.replace(key, key + '    narrow_width_m: 1.0\n')
                open(CTRL, 'w', encoding='utf-8').write(txt)
                lab = f'D_narrow_{arm}'
                for j in range(2):
                    run('D', lab + '@stuck5_lane0.65', 'qualify_nocam', 3, 2 * i + j, {}, lane='0.65', stuck_xy=STUCK_XY)
                run('D', lab + '@entry_lane0.65', 'qualify_nocam', 3, i, {}, lane='0.65', stuck_xy=STUCK_ENTRY)
                run('D', lab + '@stuck5_map', 'qualify_nocam', 3, i, {}, stuck_xy=STUCK_XY)
                run('D', lab + '@stuck18s', 'qualify_stuck', 3, i, {})
    finally:
        open(CTRL, 'w', encoding='utf-8').write(base)


def phase_e(reps=3):
    """Phase D の追試: LiDAR なし (実 ToF)・⑤出口側・レーン幅 0.60/0.70 での off/on。"""
    log('=== Phase E: 狭所の脱出動作 追試 ===')
    base = open(CTRL_BAK, encoding='utf-8').read()
    key = 'recovery_controller:\n  ros__parameters:\n'
    try:
        for i in range(reps):
            for arm in ('off', 'on'):
                txt = base if arm == 'off' else base.replace(key, key + '    narrow_width_m: 1.0\n')
                open(CTRL, 'w', encoding='utf-8').write(txt)
                lab = f'E_narrow_{arm}'
                run('E', lab + '@tof_stuck5_lane0.65', 'qualify_tof', 3, i, {}, lane='0.65', stuck_xy=STUCK_XY)
                run('E', lab + '@exit_lane0.65', 'qualify_nocam', 3, i, {}, lane='0.65', stuck_xy='3.40,5.74,15.0')
                run('E', lab + '@stuck5_lane0.60', 'qualify_nocam', 3, i, {}, lane='0.60', stuck_xy=STUCK_XY)
                run('E', lab + '@stuck5_lane0.70', 'qualify_nocam', 3, i, {}, lane='0.70', stuck_xy=STUCK_XY)
    finally:
        open(CTRL, 'w', encoding='utf-8').write(base)


def phase_f():
    """狭所切替を有効にした状態で、全 6 シナリオの回帰 (各 2 本)。"""
    log('=== Phase F: 狭所切替 on での全シナリオ回帰 ===')
    ov.SCEN.update({
        'qualify_outer': dict(DIV, use_camera='true', use_shortcut='false'),
        'final_gate':    dict(DIV, use_camera='true', arrow_dir='random'),
    })
    base = open(CTRL_BAK, encoding='utf-8').read()
    key = 'recovery_controller:\n  ros__parameters:\n'
    try:
        open(CTRL, 'w', encoding='utf-8').write(base.replace(key, key + '    narrow_width_m: 1.0\n'))
        for scen in ('qualify_full', 'qualify_tof', 'qualify_nocam', 'qualify_outer', 'qualify_stuck', 'final_gate'):
            for i in range(2):
                run('F', 'F_narrow_on', scen, 2 if scen == 'qualify_outer' else 3, i, {})
    finally:
        open(CTRL, 'w', encoding='utf-8').write(base)


def phase_g(tag='G'):
    """寸法較正 (レーン 140cm・⑤ 70/70cm) 後の確認。基準の再保存は Phase A を先に回す。"""
    log(f'=== Phase {tag}: 寸法較正後の確認 ===')
    for i in range(3):
        run(tag, f'{tag}_lane0.66', 'qualify_nocam', 3, i, {}, lane='0.66')
    for i in range(2):
        run(tag, f'{tag}_lane0.66', 'qualify_tof', 3, i, {}, lane='0.66')
    for i in range(3):
        run(tag, f'{tag}_stuck5_map', 'qualify_nocam', 3, i, {}, stuck_xy=STUCK_XY)
    for i in range(3):
        run(tag, f'{tag}_stuck5_lane0.66', 'qualify_nocam', 3, i, {}, lane='0.66', stuck_xy=STUCK_XY)
    for i in range(2):
        run(tag, f'{tag}_endurance_map', 'qualify_nocam', 30, i, {}, timeout=30 * 20 + 60)
    run(tag, f'{tag}_endurance_lane0.66', 'qualify_nocam', 30, 0, {}, lane='0.66', timeout=30 * 20 + 60)


def phase_h():
    """狭所の回頭打ち切り (元の向きで止める) と、壁の高さ 30〜119 mm 反映後の回帰。"""
    log('=== Phase H: 狭所の回頭打ち切り + 壁の高さ反映の回帰 ===')
    ov.SCEN.update({'final_gate': dict(DIV, use_camera='true', arrow_dir='random')})
    for i in range(4):
        run('H', 'H_stuck5_map', 'qualify_nocam', 3, i, {}, stuck_xy=STUCK_XY)
    for i in range(4):
        run('H', 'H_stuck5_lane0.66', 'qualify_nocam', 3, i, {}, lane='0.66', stuck_xy=STUCK_XY)
    for i in range(2):
        run('H', 'H_entry_lane0.66', 'qualify_nocam', 3, i, {}, lane='0.66', stuck_xy=STUCK_ENTRY)
    for scen, n in (('qualify_full', 2), ('qualify_tof', 2), ('qualify_stuck', 2), ('final_gate', 2)):
        for i in range(n):
            run('H', 'H_wallgap', scen, 3, i, {})


def phase_i(tag='I'):
    """脱出の再起動で向きと方向を保持する修正の確認。"""
    log(f'=== Phase {tag}: 脱出の再起動保持の確認 ===')
    for i in range(4):
        run(tag, f'{tag}_stuck5_map', 'qualify_nocam', 3, i, {}, stuck_xy=STUCK_XY)
    for i in range(4):
        run(tag, f'{tag}_stuck5_lane0.66', 'qualify_nocam', 3, i, {}, lane='0.66', stuck_xy=STUCK_XY)
    for i in range(2):
        run(tag, f'{tag}_entry_lane0.66', 'qualify_nocam', 3, i, {}, lane='0.66', stuck_xy=STUCK_ENTRY)
    for i in range(3):
        run(tag, f'{tag}_stuck18s', 'qualify_stuck', 3, i, {})


def phase_t(reps=3):
    """BLAS スレッド数の A/B (車両スタックの numpy ノード全体)。6 = 従来 (コア数)、1 = 固定。"""
    log('=== Phase T: BLAS スレッド固定の A/B ===')
    try:
        for i in range(reps):
            # 従来 = 環境変数なし (openblas はコア数ぶんのスレッド。vehicle_sim だけは自分で 1 に落とす)。
            # '6' と明示すると vehicle_sim の setdefault まで上書きして sim が遅れる (実際に踏んだ)。
            for th in ('default', '1'):
                for v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS'):
                    if th == 'default':
                        os.environ.pop(v, None)
                    else:
                        os.environ[v] = th
                run('T', f'T2_blas_{th}', 'qualify_full', 3, i, {})
                run('T', f'T2_blas_{th}', 'qualify_nocam', 3, i, {})
    finally:
        for v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS'):
            os.environ.pop(v, None)


# コア分割の試行 (設計記録「スレッド優先度とコア割り当て」の②)。Orin Nano は 6 コア。
#   帯 A/B (制御): mppi_controller / cmd_arbiter → コア 5 を専有
#   sim 側 (実車には無い): vehicle_sim / sim_viz / bench_eval → コア 3-4
#   それ以外 (知覚・融合・計画・BT ほか)                       → コア 0-2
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
        if 'night2' in cmd or 'benchmark' in cmd or 'ros2 launch' in cmd or 'ros2 topic' in cmd:
            continue
        cores = next((c for key, c in PIN_RULES if key in cmd), PIN_REST)
        subprocess.run(['taskset', '-a', '-cp', cores, pid], capture_output=True)
        n += 1
    log(f'  コア割り当てを {n} プロセスに適用')


def phase_p(reps=3):
    """コア分割の A/B。起動 9 秒後 (走行開始の前) に taskset を当てる。"""
    import threading
    log('=== Phase P: コア分割の A/B ===')
    for i in range(reps):
        for arm in ('off', 'on'):
            for scen in ('qualify_full', 'qualify_nocam'):
                if arm == 'on':
                    threading.Timer(9.0, _apply_pinning).start()
                run('P', f'P_pin_{arm}', scen, 3, i, {})


ROUTE = f'{WS}/src/minicar_planning/config/route.yaml'


def phase_r(cand_dir, names, reps=3):
    """参照線の候補 (cand_dir/route_<name>.yaml) を交互に回す A/B。route.yaml を差し替えて最後に戻す。"""
    log('=== Phase R: 参照線の候補の A/B ===')
    bak = f'{ov.SW}/route.yaml.night2.bak'
    shutil.copy(ROUTE, bak)
    try:
        for i in range(reps):
            for n in names:
                shutil.copy(f'{cand_dir}/route_{n}.yaml', ROUTE)
                run('R', f'R_{n}', 'qualify_nocam', 3, i, {})
                if os.environ.get('NIGHT2_R_TOF', '1') == '1':
                    run('R', f'R_{n}', 'qualify_tof', 3, i, {})
    finally:
        shutil.copy(bak, ROUTE)


# ---- 9/20 未明: x 較正 + 実走行の線を取り込んだ参照線での夜間検証 (ラベルを変えて取り直す) ----
LANE2 = '0.66'          # ⑤の内法の下限の見積り


def phase_b2():
    log('=== Phase B2: 耐久 30 周 (x 較正後) ===')
    for lane in (None, LANE2):
        for i in range(5):
            run('B2', f'B2_endurance_lane{lane or "map"}', 'qualify_nocam', 30, i, {}, lane=lane,
                timeout=30 * 20 + 60)


def phase_s2():
    log('=== Phase S2: ⑤の中でスタック注入 (x 較正後) ===')
    for lane in (None, LANE2):
        for i in range(4):
            run('S2', f'S2_stuck5_lane{lane or "map"}', 'qualify_nocam', 3, i, {}, lane=lane, stuck_xy=STUCK_XY)
        for i in range(2):
            run('S2', f'S2_entry_lane{lane or "map"}', 'qualify_nocam', 3, i, {}, lane=lane, stuck_xy=STUCK_ENTRY)


def phase_n2():
    log('=== Phase N2: ⑤レーン幅の感度と PP との A/B (x 較正後) ===')
    for lane in (LANE2, '0.62'):
        for scen, n in (('qualify_nocam', 4), ('qualify_tof', 3), ('qualify_full', 3)):
            for i in range(n):
                run('N2', f'N2_lane{lane}', scen, 3, i, {}, lane=lane)
    for i in range(3):
        for scen in ('qualify_nocam', 'nocam_pp'):          # MPPI と PP を交互に
            run('N2', 'N2_ab', scen, 3, i, {})


CONFIGS2 = [
    ('C2_null',        {}),
    ('C2_ay68',        {'ay_limit': 6.8, 'local_planner.ay_limit': 6.8}),
    ('C2_ay76',        {'ay_limit': 7.6, 'local_planner.ay_limit': 7.6}),
    ('C2_ay80',        {'ay_limit': 8.0, 'local_planner.ay_limit': 8.0}),
    ('C2_wwall_x15',   {'w_wall': 92.4}),
    ('C2_wwall_half',  {'w_wall': 30.8}),
    ('C2_wcte_x15',    {'w_cte': 39.5}),
    ('C2_wcte_half',   {'w_cte': 13.2}),
    ('C2_whead14',     {'w_head': 14.0}),
    ('C2_fnarrow090',  {'f_narrow': 0.90}),
    ('C2_null_again',  {}),
]


def phase_c2():
    log('=== Phase C2: パラメータ掃引 (x 較正後) ===')
    for label, o in CONFIGS2:
        shutil.copy(ov.YAML_BAK, ov.YAML)
        if o:
            ov.apply_overrides(o)
        log(f'--- {label}: {o}')
        try:
            for i in range(3):
                run('C2', label, 'qualify_nocam', 3, i, o)
            for i in range(2):
                run('C2', label, 'qualify_tof', 3, i, o)
            for i in range(2):
                run('C2', label + '@lane', 'qualify_nocam', 3, i, o, lane=LANE2)
            run('C2', label + '@stuck5', 'qualify_nocam', 3, 0, o, lane=LANE2, stuck_xy=STUCK_XY)
        finally:
            shutil.copy(ov.YAML_BAK, ov.YAML)


def phase_f2():
    """f_narrow 0.90 の追試 (帰無と交互)。"""
    log('=== Phase F2: f_narrow 0.90 の追試 ===')
    try:
        for i in range(5):
            for label, o in (('F2_null', {}), ('F2_fnarrow090', {'f_narrow': 0.90})):
                shutil.copy(ov.YAML_BAK, ov.YAML)
                if o:
                    ov.apply_overrides(o)
                run('F2', label, 'qualify_nocam', 3, i, o)
                if i < 3:
                    run('F2', label + '@lane0.62', 'qualify_nocam', 3, i, o, lane='0.62')
    finally:
        shutil.copy(ov.YAML_BAK, ov.YAML)


def phase_g3():
    """f_narrow 0.90 を採用した後の回帰 (他シナリオと ⑤内スタック)。"""
    log('=== Phase G3: f_narrow 0.90 採用後の回帰 ===')
    ov.SCEN.update({'final_gate': dict(DIV, use_camera='true', arrow_dir='random')})
    for scen, n in (('qualify_full', 2), ('qualify_tof', 2), ('qualify_stuck', 2), ('final_gate', 2)):
        for i in range(n):
            run('G3', 'G3_reg', scen, 3, i, {})
    for i in range(3):
        run('G3', 'G3_stuck5_lane0.62', 'qualify_nocam', 3, i, {}, lane='0.62', stuck_xy=STUCK_XY)
    for i in range(2):
        run('G3', 'G3_tof_lane0.62', 'qualify_tof', 3, i, {}, lane='0.62')


def phase_f3():
    """Pure Pursuit 側 (path_follow_controller) の f_narrow 0.90 の検証。帰無と交互、PP で走らせる。"""
    log('=== Phase F3: PP の f_narrow 0.90 ===')
    try:
        for i in range(5):
            for label, o in (('F3_pp_null', {}), ('F3_pp_fnarrow090', {'path_follow_controller.f_narrow': 0.90})):
                shutil.copy(ov.YAML_BAK, ov.YAML)
                if o:
                    ov.apply_overrides(o)
                run('F3', label, 'nocam_pp', 3, i, o)
                if i < 3:
                    run('F3', label + '@lane0.62', 'nocam_pp', 3, i, o, lane='0.62')
    finally:
        shutil.copy(ov.YAML_BAK, ov.YAML)


# 地図は現行のまま、実物の形だけを変える (推定で置いた寸法が外れていた場合)。
MISMATCH = [
    ('M_null',          {}, None),
    ('M_tip+0.3',       {'tip_dx': 0.30}, None),
    ('M_tip-0.3',       {'tip_dx': -0.30}, None),
    ('M_tip+0.6',       {'tip_dx': 0.60}, None),          # 図形どおり (8.74) に近い
    ('M_rw1.10',        {'rw_y0': 1.10}, None),           # 右下の斜め板が緩い・右上がきつい
    ('M_rw1.70',        {'rw_y0': 1.70}, None),           # 右下がきつい・右上が緩い
    ('M_top+0.3',       {'top_end_dx': 0.30}, None),      # 右上の斜め板の起点が図形どおり (8.96)
    ('M_top-0.2',       {'top_end_dx': -0.20}, None),     # ④の北の出口がさらに狭い
    ('M_plate_e',       {}, '0.15,0'),
    ('M_plate_w',       {}, '-0.15,0'),
    ('M_plate_n',       {}, '0,0.15'),
    ('M_plate_s',       {}, '0,-0.15'),
    ('M_tip-0.3_rw1.1', {'tip_dx': -0.30, 'rw_y0': 1.10}, None),
    ('M_null_again',    {}, None),
]


def phase_m():
    log('=== Phase M: 地図と実物の食い違い ===')
    for label, geom, plate in MISMATCH:
        log(f'--- {label}: geom {geom} plate {plate}')
        for i in range(2):
            run('M', label, 'qualify_nocam', 3, i, {}, geom=geom, plate=plate)
        for i in range(2):
            run('M', label, 'qualify_tof', 3, i, {}, geom=geom, plate=plate)


# 車両モデルのずれ: 制御側 (planning.yaml の車両モデル) は現行のまま、sim のプラント (sim.yaml) だけを動かす。
# 較正 3 項目 (μ / 舵の実現率 / タイヤ径・減速比) が未実測なので、外れていた時に何が起きるかを見る。
SIMYAML = f'{WS}/src/minicar_sim/config/sim.yaml'
_MU = dict(mu_carpet=0.85, mu_turf=1.05, mu_slip_plate=0.25, mu_rough=0.55, mu_slope=0.70)
PLANT = [
    ('V_null',        {}),
    ('V_mu_x0.8',     {f'vehicle_sim.{k}': round(v * 0.8, 3) for k, v in _MU.items()}),
    ('V_mu_x1.2',     {f'vehicle_sim.{k}': round(v * 1.2, 3) for k, v in _MU.items()}),
    ('V_steer_x0.8',  {'vehicle_sim.max_steer_rad': 0.336}),      # 舵の実現率 0.8 (切れ角が足りない)
    ('V_steer_x1.2',  {'vehicle_sim.max_steer_rad': 0.504}),      # 舵の実現率 1.2 (切れすぎる)
    ('V_speed_-5%',   {'vehicle_sim.max_speed_mps': 2.85}),       # タイヤ径・減速比のずれ (実速が指令より遅い)
    ('V_speed_+5%',   {'vehicle_sim.max_speed_mps': 3.15}),
    ('V_accel_tau2x', {'vehicle_sim.accel_time_constant': 0.70}), # 縦の応答が倍遅い
    ('V_worst',       dict({f'vehicle_sim.{k}': round(v * 0.8, 3) for k, v in _MU.items()},
                           **{'vehicle_sim.max_steer_rad': 0.336, 'vehicle_sim.max_speed_mps': 3.15})),
    ('V_null_again',  {}),
]


def phase_v():
    log('=== Phase V: 車両モデルのずれ (プラントだけ動かす) ===')
    bak = f'{ov.SW}/sim.yaml.night2.bak'
    shutil.copy(SIMYAML, bak)
    live = ov.YAML
    try:
        for label, o in PLANT:
            shutil.copy(bak, SIMYAML)
            if o:
                ov.YAML = SIMYAML
                ov.apply_overrides(o)
                ov.YAML = live
            log(f'--- {label}: {o}')
            for i in range(3):
                run('V', label, 'qualify_nocam', 3, i, o)
            for i in range(2):
                run('V', label, 'qualify_tof', 3, i, o)
    finally:
        ov.YAML = live
        shutil.copy(bak, SIMYAML)


def phase_w():
    """壁の硬い障壁 (w_wall_hard) の A/B。食い違い条件 (右壁の下端 1.10 = ④の北の出口が狭い) と地図どおりで。"""
    log('=== Phase W: 壁の硬い障壁 w_wall_hard の A/B ===')
    arms = (('W_hard0', {}), ('W_hard3200', {'w_wall_hard': 3200.0}), ('W_hard800', {'w_wall_hard': 800.0}))
    try:
        for i in range(3):
            for label, o in arms:
                shutil.copy(ov.YAML_BAK, ov.YAML)
                if o:
                    ov.apply_overrides(o)
                run('W', label + '@rw1.10', 'qualify_nocam', 3, i, o, geom={'rw_y0': 1.10})
                run('W', label + '@rw1.10', 'qualify_tof', 3, i, o, geom={'rw_y0': 1.10})
                run('W', label + '@top-0.2', 'qualify_tof', 3, i, o, geom={'top_end_dx': -0.20})
                run('W', label, 'qualify_nocam', 3, i, o)
    finally:
        shutil.copy(ov.YAML_BAK, ov.YAML)


def phase_r3(cand_dir, names, reps=3):
    """④の入口の東側の参照線 A/B。ふくらみは一部の周でしか出ないので LiDAR なしの 30 周で比べる。"""
    log('=== Phase R3: 参照線の局所の壁余裕 A/B (LiDAR なし 30 周) ===')
    bak = f'{ov.SW}/route.yaml.night2.bak'
    shutil.copy(ROUTE, bak)
    try:
        for i in range(reps):
            for n in names:
                shutil.copy(f'{cand_dir}/route_{n}.yaml', ROUTE)
                run('R3', f'R3_{n}', 'qualify_tof', 30, i, {}, timeout=30 * 20 + 60)
                run('R3', f'R3_{n}', 'qualify_nocam', 3, i, {})
    finally:
        shutil.copy(bak, ROUTE)


def phase_fs():
    """坂道の出口 (L3 への右折) のふくらみに、坂道での減速 f_slope 0.90 → 0.75 が効くか。LiDAR なし 30 周で比べる。"""
    log('=== Phase FS: f_slope 0.75 ===')
    try:
        for i in range(3):
            for label, o in (('FS_0.90', {}), ('FS_0.75', {'f_slope': 0.75})):
                shutil.copy(ov.YAML_BAK, ov.YAML)
                if o:
                    ov.apply_overrides(o)
                run('FS', label, 'qualify_tof', 30, i, o, timeout=30 * 20 + 60)
                run('FS', label, 'qualify_nocam', 3, i, o)
    finally:
        shutil.copy(ov.YAML_BAK, ov.YAML)


def phase_r2(cand_dir, names, reps=2):
    """④の北の出口の壁余裕を広げた参照線の A/B。地図どおり + 食い違い 2 条件。"""
    log('=== Phase R2: ④の北の出口の参照線 A/B ===')
    bak = f'{ov.SW}/route.yaml.night2.bak'
    shutil.copy(ROUTE, bak)
    try:
        for i in range(reps):
            for n in names:
                shutil.copy(f'{cand_dir}/route_{n}.yaml', ROUTE)
                run('R2', f'R2_{n}', 'qualify_nocam', 3, i, {})
                run('R2', f'R2_{n}', 'qualify_tof', 3, i, {})
                run('R2', f'R2_{n}@rw1.10', 'qualify_nocam', 3, i, {}, geom={'rw_y0': 1.10})
                run('R2', f'R2_{n}@rw1.10', 'qualify_tof', 3, i, {}, geom={'rw_y0': 1.10})
                run('R2', f'R2_{n}@top-0.2', 'qualify_tof', 3, i, {}, geom={'top_end_dx': -0.20})
    finally:
        shutil.copy(bak, ROUTE)


# 「ずれを較正で制御側へ教えれば戻るか」: プラントのずれ + それに合わせた制御側の値
_MU08 = {f'vehicle_sim.{k}': round(v * 0.8, 3) for k, v in _MU.items()}
_AY08 = round(0.86 * 0.85 * 0.8 * 9.81, 2)          # μg の 86 % (現行の流儀) を μ×0.8 で取り直す = 5.74
CALIB = [
    ('V2_steer0.8_cal', {'vehicle_sim.max_steer_rad': 0.336}, {'steer_realization': 0.8}),
    ('V2_mu0.8_cal',    _MU08, {'ay_limit': _AY08, 'local_planner.ay_limit': _AY08}),
    ('V2_worst_cal',    dict(_MU08, **{'vehicle_sim.max_steer_rad': 0.336, 'vehicle_sim.max_speed_mps': 3.15}),
                        {'steer_realization': 0.8, 'ay_limit': _AY08, 'local_planner.ay_limit': _AY08}),
]


def phase_v2():
    log('=== Phase V2: ずれを較正で制御側へ教えた場合 ===')
    bak = f'{ov.SW}/sim.yaml.night2.bak'
    shutil.copy(SIMYAML, bak)
    live = ov.YAML
    try:
        for label, plant, ctrl in CALIB:
            shutil.copy(bak, SIMYAML)
            shutil.copy(ov.YAML_BAK, live)
            ov.YAML = SIMYAML
            ov.apply_overrides(plant)
            ov.YAML = live
            ov.apply_overrides(ctrl)
            log(f'--- {label}: plant {plant} ctrl {ctrl}')
            for i in range(3):
                run('V2', label, 'qualify_nocam', 3, i, ctrl)
            for i in range(2):
                run('V2', label, 'qualify_tof', 3, i, ctrl)
    finally:
        ov.YAML = live
        shutil.copy(bak, SIMYAML)
        shutil.copy(ov.YAML_BAK, live)


def phase_v3():
    """摩擦 -20 % のプラントで、ay_limit をどこまで下げれば余裕が戻るか。地図どおりの μ での代償も測る。"""
    log('=== Phase V3: 低μ での ay_limit の下げ幅 ===')
    bak = f'{ov.SW}/sim.yaml.night2.bak'
    shutil.copy(SIMYAML, bak)
    live = ov.YAML
    try:
        for ay in (5.0, 4.5, 4.0):
            ctrl = {'ay_limit': ay, 'local_planner.ay_limit': ay}
            for plant_name, plant in (('mu0.8', _MU08), ('mu1.0', {})):
                shutil.copy(bak, SIMYAML)
                shutil.copy(ov.YAML_BAK, live)
                if plant:
                    ov.YAML = SIMYAML
                    ov.apply_overrides(plant)
                    ov.YAML = live
                ov.apply_overrides(ctrl)
                for i in range(3 if plant else 2):
                    run('V3', f'V3_ay{ay}@{plant_name}', 'qualify_nocam', 3, i, ctrl)
    finally:
        ov.YAML = live
        shutil.copy(bak, SIMYAML)
        shutil.copy(ov.YAML_BAK, live)


STRESS_PY = "import numpy as np\nm=np.random.rand(200,200)\nwhile True:\n    m=(m@m)%1.0\n"


def phase_cpu(reps=3):
    """CPU 負荷をわざとかけた時の頑健性と、コア分割の効果。
    負荷 = 1 スレッドの numpy ループ n 本 (録画・カメラ処理・他プロセスの代わり)。分割 on では負荷もコア 0-4 へ寄せる
    (= 実機で「制御以外は全部コア 0-4」にする運用の再現)。"""
    import threading
    log('=== Phase CPU: 負荷下の頑健性とコア分割 ===')
    for i in range(reps):
        for n in (3, 5):
            for pin in ('off', 'on'):
                for scen in ('qualify_tof', 'qualify_nocam'):
                    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
                    pre = ['taskset', '-c', '0-4'] if pin == 'on' else []
                    procs = [subprocess.Popen(pre + ['timeout', '130', sys.executable, '-c', STRESS_PY], env=env,
                                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for _ in range(n)]
                    if pin == 'on':
                        threading.Timer(9.0, _apply_pinning).start()
                    try:
                        run('CPU', f'CPU_load{n}_pin{pin}', scen, 3, i, {})
                    finally:
                        for pr in procs:
                            pr.terminate()


def phase_cpu2(reps=3, n=3):
    """CPU が詰まった時の逃げ道: サンプル数 K 96 → 64 と、縮退の判定 solve_p95_limit_ms 20 → 30。負荷 n 本・分割なし。"""
    log('=== Phase CPU2: 負荷下の逃げ道 (K 64 / 縮退の判定 30 ms) ===')
    arms = (('CPU2_null', {}), ('CPU2_K64', {'n_samples': 64}), ('CPU2_lim30', {'solve_p95_limit_ms': 30.0}),
            ('CPU2_K64_lim30', {'n_samples': 64, 'solve_p95_limit_ms': 30.0}))
    try:
        for i in range(reps):
            for label, o in arms:
                shutil.copy(ov.YAML_BAK, ov.YAML)
                if o:
                    ov.apply_overrides(o)
                for scen in ('qualify_tof', 'qualify_nocam'):
                    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
                    procs = [subprocess.Popen(['timeout', '130', sys.executable, '-c', STRESS_PY], env=env,
                                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) for _ in range(n)]
                    try:
                        run('CPU2', label, scen, 3, i, o)
                    finally:
                        for pr in procs:
                            pr.terminate()
    finally:
        shutil.copy(ov.YAML_BAK, ov.YAML)


def phase_cpu3():
    """K 64 + 縮退の判定 30 ms の、無負荷での回帰 (帰無と交互)。"""
    log('=== Phase CPU3: K64 + lim30 の無負荷での回帰 ===')
    arms = (('CPU3_null', {}), ('CPU3_K64_lim30', {'n_samples': 64, 'solve_p95_limit_ms': 30.0}))
    try:
        for i in range(4):
            for label, o in arms:
                shutil.copy(ov.YAML_BAK, ov.YAML)
                if o:
                    ov.apply_overrides(o)
                run('CPU3', label, 'qualify_nocam', 3, i, o)
                if i < 3:
                    run('CPU3', label, 'qualify_tof', 3, i, o)
                if i < 2:
                    run('CPU3', label, 'qualify_full', 3, i, o)
    finally:
        shutil.copy(ov.YAML_BAK, ov.YAML)


def phase_z():
    """最終構成 (f_narrow 0.90・参照線 = 実走行の線 + ④北出口 0.40 m) での耐久。構成 3 種 × 30 周 × 3 本。"""
    log('=== Phase Z: 最終構成での耐久 (nocam / full / tof) ===')
    for i in range(3):
        for scen in ('qualify_nocam', 'qualify_full', 'qualify_tof'):
            run('Z', 'Z_endurance', scen, 30, i, {}, timeout=30 * 20 + 60)


def phase_z2():
    """9/20 に採用した全設定 (f_narrow 0.90・④北出口 0.40 m・K 64・縮退の判定 30 ms) での最後の確認。"""
    log('=== Phase Z2: 最終構成の確認 (耐久 + ⑤内スタック) ===')
    for i in range(3):
        run('Z2', 'Z2_stuck5_lane0.66', 'qualify_nocam', 3, i, {}, lane='0.66', stuck_xy=STUCK_XY)
    for i in range(2):
        for scen in ('qualify_nocam', 'qualify_full', 'qualify_tof'):
            run('Z2', 'Z2_endurance', scen, 30, i, {}, timeout=30 * 20 + 60)


def phase_q():
    """予選の 10 分枠の模擬: 実戦の構成 (全センサ) で発進から 3 周を 10 本連続。"""
    log('=== Phase Q: 予選の 10 分枠の模擬 (qualify_full × 10) ===')
    for i in range(10):
        run('Q', 'Q_session', 'qualify_full', 3, i, {})


CONFIGS = [
    ('C0_null',        {}),
    ('C1_fnarrow060',  {'f_narrow': 0.60}),
    ('C2_fnarrow090',  {'f_narrow': 0.90}),
    ('C3_wwall_x15',   {'w_wall': 92.4}),
    ('C4_wwall_half',  {'w_wall': 30.8}),
    ('C5_wcte_x15',    {'w_cte': 39.5}),
    ('C6_wcte_half',   {'w_cte': 13.2}),
    ('C7_ay68',        {'ay_limit': 6.8, 'local_planner.ay_limit': 6.8}),
    ('C8_ay76',        {'ay_limit': 7.6, 'local_planner.ay_limit': 7.6}),
    ('C9_whead14',     {'w_head': 14.0}),
    ('C10_K64',        {'n_samples': 64}),
    ('C11_sigma008',   {'sigma_steer': 0.08}),
    ('C0_null_again',  {}),
]


def main():
    ph = sys.argv[1]
    ov.DONE = ov.done_keys()
    if not os.path.exists(ov.YAML_BAK):
        shutil.copy(ov.YAML, ov.YAML_BAK)
    log(f'night2 {ph} 開始 (済み {len(ov.DONE)} 件)。load {ov.loadavg()} desktop {ov.desktop_load()}%')
    ov.ros_daemon_restart()
    try:
        if ph == 'A':
            phase_a()
        elif ph == 'N':
            phase_n()
        elif ph == 'S':
            phase_s()
        elif ph == 'B':
            phase_b()
        elif ph == 'C':
            for label, o in CONFIGS:
                config_set(label, o)
        elif ph == 'D':
            phase_d(int(sys.argv[2]) if len(sys.argv) > 2 else 3)
        elif ph == 'E':
            phase_e()
        elif ph == 'F':
            phase_f()
        elif ph in ('G', 'GX'):
            phase_g(ph)          # GX = x 方向 (板の枚数) の較正後
        elif ph == 'H':
            phase_h()
        elif ph in ('I', 'J', 'K'):
            phase_i(ph)
        elif ph == 'T':
            phase_t()
        elif ph == 'P':
            phase_p()
        elif ph == 'R':
            phase_r(sys.argv[2], sys.argv[3:])
        elif ph in ('B2', 'S2', 'N2', 'C2'):
            {'B2': phase_b2, 'S2': phase_s2, 'N2': phase_n2, 'C2': phase_c2}[ph]()
        elif ph == 'F2':
            phase_f2()
        elif ph == 'G3':
            phase_g3()
        elif ph == 'F3':
            phase_f3()
        elif ph == 'M':
            phase_m()
        elif ph == 'V':
            phase_v()
        elif ph == 'W':
            phase_w()
        elif ph == 'FS':
            phase_fs()
        elif ph == 'R3':
            phase_r3(sys.argv[2], sys.argv[3:])
        elif ph == 'R2':
            phase_r2(sys.argv[2], sys.argv[3:])
        elif ph == 'CPU':
            phase_cpu()
        elif ph == 'CPU2':
            phase_cpu2()
        elif ph == 'CPU3':
            phase_cpu3()
        elif ph == 'Z2':
            phase_z2()
        elif ph in ('Z', 'Q', 'V2', 'V3'):
            {'Z': phase_z, 'Q': phase_q, 'V2': phase_v2, 'V3': phase_v3}[ph]()
        elif ph == 'X':
            o = {}
            for kv in sys.argv[3:]:
                k, v = kv.split('=')
                o[k] = float(v) if '.' in v else int(v)
            config_set(sys.argv[2], o)
    finally:
        if ph in ('C', 'X', 'C2'):
            shutil.copy(ov.YAML_BAK, ov.YAML)
        ov.benchmark.kill_stack()
    log(f'NIGHT2_{ph}_DONE')


if __name__ == '__main__':
    main()
