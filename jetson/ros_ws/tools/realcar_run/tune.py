#!/usr/bin/env python3
"""走行スタックを落とさずに速度の段を変える。usage: tune.py [v=<m/s>] [ay=<m/s2>] [decel=<m/s2>] [生の指定 node.param=値 ...]

  v      直線の速度上限。cmd_arbiter / mppi / local_planner と、ブリッジのスロットル上限・見積もりの上限を組で変える
  ay     角の横加速度の上限 (mppi / local_planner)
  decel  計画の減速度 (mppi の decel・rollout_a_decel、local_planner)
受け口は minicar_common/live_params.py。今の段は tune_state.json に残す (arm.sh で作り直した後は yaml / VMAX に戻る)。
"""
import json, os, sys, time
import rclpy
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType

FF_GAIN, FF_OFFSET = 9.0, 0.045       # ブリッジの見積もりの式 v = 9.0 * (thr - 0.045) (hw_params の rpm_model_fwd_*、2026-10-29 に 10 / 0.075 から)
S = os.path.dirname(os.path.abspath(__file__))


def plan(key, v):
    if key == 'v':
        return [('cmd_arbiter', 'max_speed_mps', v), ('mppi_controller', 'v_max', v),
                ('local_planner', 'v_max', v), ('local_planner', 'v_max_straight', v),
                # ✎ 2026-11-04: race.launch.py の起動時の式と同じにした (見積もりの式で v の 1.3 倍・0.16〜0.38、見積もりの上限は
                #   hw_params の 3.05 のまま)。前は v ÷ 9.0 + 0.05・上限 v + 0.05 で、走行中に段を上げると sim で確かめた値と違っていた
                ('arduino_bridge', 'rpm_model_max_throttle', max(0.16, min(0.38, round(1.3 * v / FF_GAIN + FF_OFFSET, 3)))),
                ('arduino_bridge', 'rpm_model_v_max', 3.05)]
    if key == 'ay':
        return [('mppi_controller', 'ay_limit', v), ('local_planner', 'ay_limit', v)]
    if key == 'decel':
        return [('mppi_controller', 'decel', v), ('mppi_controller', 'rollout_a_decel', v), ('local_planner', 'decel', v)]
    node, name = key.split('.', 1)
    return [(node, name, v)]


def main():
    sets, asked = [], {}
    for a in sys.argv[1:]:
        k, v = a.split('='); asked[k] = float(v); sets += plan(k, float(v))
    if not sets:
        print(__doc__); print(open(S + '/tune_state.json').read() if os.path.exists(S + '/tune_state.json') else '(まだ変更なし)'); return 0
    rclpy.init(); n = rclpy.create_node('tune'); bad = 0
    by = {}
    for node, name, v in sets: by.setdefault(node, []).append((name, v))
    for node, items in by.items():
        c = n.create_client(SetParameters, f'/{node}/set_parameters')
        if not c.wait_for_service(timeout_sec=3.0):
            print(f'★ {node}: 応答なし (起動していない)'); bad += 1; continue
        req = SetParameters.Request(parameters=[Parameter(name=k, value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(v))) for k, v in items])
        f = c.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=3.0)
        res = f.result().results if f.result() else []
        for (k, v), r in zip(items, res or [None] * len(items)):
            ok = r is not None and r.successful
            bad += not ok
            print(f'{"  " if ok else "★ "}{node}.{k} = {v:g}' + ('' if ok else f'  失敗 {getattr(r, "reason", "応答なし")}'))
    st = json.load(open(S + '/tune_state.json')) if os.path.exists(S + '/tune_state.json') else {}
    if not bad:
        st.update(asked); st['t'] = time.strftime('%H:%M:%S'); json.dump(st, open(S + '/tune_state.json', 'w'))
    print('今の段:', st)
    return 1 if bad else 0


sys.exit(main())
