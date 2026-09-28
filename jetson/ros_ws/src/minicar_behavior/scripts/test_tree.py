#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BehaviorTree のロジック単体テスト。ROS も実車も不要。

minicar_msgs をスタブに差し替えてから race_tree を読み込むことで、
ツリーの分岐だけを PC 上で検証できる。
ギミックの優先順位を変えたときは、まずこれを通してから実車に載せること。

  python3 test_tree.py            # 全シナリオを実行
  python3 test_tree.py -v         # 各ティックのツリー状態も表示
"""

import sys
import types


# =====================================================================
# minicar_msgs のスタブ (ROS 非依存で読み込むため)
# =====================================================================
def install_msg_stubs():
    if 'minicar_msgs.msg' in sys.modules:
        return

    class ZoneState:
        ZONE_UNKNOWN = 0
        ZONE_NORMAL = 1
        ZONE_TUNNEL = 2
        ZONE_SLOPE = 3
        ZONE_LIGHT_DISTURB = 4
        ZONE_MU_CHANGE = 5
        ZONE_NARROW = 6
        ZONE_ARROW_GATE = 7
        ZONE_ROUGH = 8
        ZONE_PARKING = 9

    class RaceStatus:
        MODE_IDLE = 0
        MODE_QUALIFY = 1
        MODE_FINAL = 2
        PHASE_IDLE = 0
        PHASE_RACING = 1
        PHASE_PARKING = 2
        PHASE_FINISHED = 3
        PHASE_RECOVERY = 4

    class ArrowSign:
        DIR_UNKNOWN = 0
        DIR_LEFT = 1
        DIR_RIGHT = 2

    class SurfaceState:
        SURF_NORMAL = 0
        SURF_LOW_MU = 1
        SURF_HIGH_MU = 2
        SURF_ROUGH = 3

    class DriveCommand:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None)
            self.source = ''
            self.priority = 0
            self.speed_mps = 0.0
            self.steer_norm = 0.0
            self.use_raw_throttle = False
            self.throttle_norm = 0.0
            self.brake = False
            self.disarm = False
            self.timeout_s = 0.0

    class LaneInfo:
        SOURCE_NONE = 0
        SOURCE_COLOR = 1
        SOURCE_EDGE = 2
        SOURCE_RANGE = 3

    class ParkingTarget:
        SLOT_NONE = 0
        SLOT_P1 = 1
        SLOT_P2 = 2
        SLOT_P3 = 3

    class VehicleStatus:
        pass

    class OpponentInfo:
        RELPOS_AHEAD = 0
        RELPOS_LEFT = 1
        RELPOS_RIGHT = 2

    mod = types.ModuleType('minicar_msgs.msg')
    for cls in (ZoneState, RaceStatus, ArrowSign, SurfaceState, DriveCommand,
                LaneInfo, ParkingTarget, VehicleStatus, OpponentInfo):
        setattr(mod, cls.__name__, cls)

    pkg = types.ModuleType('minicar_msgs')
    pkg.msg = mod
    sys.modules['minicar_msgs'] = pkg
    sys.modules['minicar_msgs.msg'] = mod


install_msg_stubs()

import py_trees                                        # noqa: E402
from minicar_msgs.msg import ZoneState, RaceStatus, ArrowSign  # noqa: E402
from race_tree import build_tree                       # noqa: E402


# =====================================================================
# BTContext のフェイク
# =====================================================================
class FakeLogger:
    def info(self, msg):
        pass

    def warn(self, msg):
        pass

    def error(self, msg):
        pass


class FakeNode:
    def get_logger(self):
        return FakeLogger()

    def get_clock(self):
        return types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(to_msg=lambda: None))


class FakeContext:
    """BTContext のうち、ツリーが実際に読む属性だけを持つ。"""

    def __init__(self):
        self.node = FakeNode()
        self.run = True
        self.stuck = False
        self.turnaround = False
        self.turnaround_done = False
        self.recovery_done = False
        self.parking_done = False
        self.parking_ready = False
        self.lane = types.SimpleNamespace(valid=True, confidence=0.8)
        self._lane_valid = True
        self._zone = ZoneState.ZONE_NORMAL
        self._phase = RaceStatus.PHASE_RACING
        self._mode = RaceStatus.MODE_QUALIFY
        self._arrow = ArrowSign.DIR_UNKNOWN
        self._opponent_ahead = False
        self.opponent = None
        # 経路計画とフュージョン (既定は「無い」= PlannedDrive 枝は通らない)
        self.plan = None
        self.fusion = None
        self._plan_valid = False
        self._fusion_sources = 0
        # 本体 (BTContext) と同じ、ティック単位のヒステリシス
        self.plan_usable = False
        self._plan_ok_n = 0
        self._plan_ng_n = 0
        self.plan_min_clearance = 0.10
        self.plan_on_ticks = 3
        self.plan_off_ticks = 6

        # ゴール後の減速 (use_mppi のときだけ枝がある)
        self._finish_cooldown = False
        self.finish_side = 0
        self.mppi_usable = True
        self.finish_request = None

        self.active_controller = ''
        self.gate_direction = 0
        self.state_label = ''
        self.drive_cmds = []

    # --- BTContext と同じインターフェース ---
    @property
    def lane_valid(self):
        return self._lane_valid

    @property
    def zone_id(self):
        return self._zone

    @property
    def finish_cooldown(self):
        # 本体と同じく /run が false なら減速はしない
        return self.run and self._finish_cooldown

    @property
    def race_phase(self):
        return self._phase

    @property
    def arrow_direction(self):
        return self._arrow

    @property
    def race_mode(self):
        return self._mode

    @property
    def is_final(self):
        return self._mode == RaceStatus.MODE_FINAL

    @property
    def opponent_ahead(self):
        return self._opponent_ahead

    @property
    def plan_valid(self):
        return self._plan_valid

    @property
    def plan_blocked(self):
        return self.plan is not None and bool(self.plan.blocked)

    @property
    def fusion_fresh(self):
        return self.fusion is not None

    def begin_tick(self):
        self.active_controller = ''
        self.gate_direction = 0
        self.finish_request = None
        self.drive_cmds = []
        self._update_plan_gate()

    def _update_plan_gate(self):
        raw = (self.plan_valid
               and self.plan.clearance_m >= self.plan_min_clearance)
        if raw:
            self._plan_ok_n += 1
            self._plan_ng_n = 0
        else:
            self._plan_ng_n += 1
            self._plan_ok_n = 0
        if self.plan_usable:
            if self._plan_ng_n >= self.plan_off_ticks:
                self.plan_usable = False
        elif self._plan_ok_n >= self.plan_on_ticks:
            self.plan_usable = True

    def end_tick(self):
        pass

    def set_controller(self, name):
        self.active_controller = name

    def set_gate_direction(self, d):
        self.gate_direction = int(d)

    def set_finish_cooldown(self, side):
        self.finish_request = int(side)

    def publish_drive(self, cmd):
        self.drive_cmds.append(cmd)

    def publish_state(self, text):
        self.state_label = text

    def clear_stuck(self):
        self.stuck = False
        self.recovery_done = False


# =====================================================================
# テストシナリオ
# =====================================================================
def scenario(name, setup, expect_controller=None, expect_state=None,
             expect_gate=None, expect_disarm=None, ticks=1, verbose=False,
             params=None, expect_finish=None):
    ctx = FakeContext()
    setup(ctx)

    root = build_tree(ctx, params)
    tree = py_trees.trees.BehaviourTree(root)
    tree.setup(timeout=1.0)

    for _ in range(ticks):
        ctx.begin_tick()
        tree.tick()
        ctx.end_tick()

    if verbose:
        print(py_trees.display.unicode_tree(root, show_status=True,
                                            show_only_visited=True))

    errors = []
    if expect_controller is not None and ctx.active_controller != expect_controller:
        errors.append(f"controller: 期待={expect_controller!r} "
                      f"実際={ctx.active_controller!r}")
    if expect_state is not None and ctx.state_label != expect_state:
        errors.append(f"state: 期待={expect_state!r} 実際={ctx.state_label!r}")
    if expect_gate is not None and ctx.gate_direction != expect_gate:
        errors.append(f"gate: 期待={expect_gate} 実際={ctx.gate_direction}")
    if expect_finish is not None and ctx.finish_request != expect_finish:
        errors.append(f"finish: 期待={expect_finish!r} 実際={ctx.finish_request!r}")
    if expect_disarm is not None:
        got = any(c.disarm for c in ctx.drive_cmds)
        if got != expect_disarm:
            errors.append(f"disarm: 期待={expect_disarm} 実際={got}")

    status = 'OK  ' if not errors else 'FAIL'
    print(f"[{status}] {name}")
    for e in errors:
        print(f"         {e}")
    return not errors


def main():
    verbose = '-v' in sys.argv
    results = []

    def s(**kw):
        def setup(ctx):
            for k, v in kw.items():
                if k == 'zone':
                    ctx._zone = v
                elif k == 'phase':
                    ctx._phase = v
                elif k == 'mode':
                    ctx._mode = v
                elif k == 'arrow':
                    ctx._arrow = v
                elif k == 'opponent_ahead':
                    ctx._opponent_ahead = v
                    ctx.opponent = types.SimpleNamespace(distance_m=0.6) if v else None
                elif k == 'plan':
                    # (valid, clearance_m) のタプルで指定する
                    valid, clearance = v
                    ctx._plan_valid = bool(valid)
                    ctx.plan = types.SimpleNamespace(
                        valid=bool(valid), clearance_m=float(clearance),
                        blocked=not bool(valid))
                elif k == 'fusion_sources':
                    ctx._fusion_sources = int(v)
                    ctx.fusion = types.SimpleNamespace(range_sources=int(v))
                elif k == 'finish_cooldown':
                    ctx._finish_cooldown = bool(v)
                elif k == 'lane_valid':
                    ctx._lane_valid = v
                    ctx.lane = types.SimpleNamespace(
                        valid=v, confidence=0.8 if v else 0.0)
                else:
                    setattr(ctx, k, v)
        return setup

    print("=== BehaviorTree ロジック検証 ===\n")

    # --- 停止条件 ---
    results.append(scenario(
        "/run が false → 停止 + ディスアーム",
        s(run=False), expect_controller='', expect_state='IDLE',
        expect_disarm=True, verbose=verbose))

    results.append(scenario(
        "レース終了 → 停止 + ディスアーム",
        s(phase=RaceStatus.PHASE_FINISHED), expect_state='IDLE',
        expect_disarm=True, verbose=verbose))

    # --- ゴール後の減速 (use_mppi) ---
    mppi = {'use_mppi': True}
    results.append(scenario(
        "ゴール直後 (use_mppi) → MPPI で端へ寄せて減速、ディスアームしない",
        s(phase=RaceStatus.PHASE_FINISHED, finish_cooldown=True),
        expect_controller='mppi', expect_state='FINISH_COOLDOWN',
        expect_finish=0, expect_disarm=False, params=mppi, verbose=verbose))

    results.append(scenario(
        "ゴール後の減速が終わった → 停止 + ディスアーム",
        s(phase=RaceStatus.PHASE_FINISHED, finish_cooldown=False),
        expect_state='IDLE', expect_finish=None, expect_disarm=True,
        params=mppi, verbose=verbose))

    results.append(scenario(
        "ゴール直後でも MPPI が不健全 → 従来どおり即停止",
        s(phase=RaceStatus.PHASE_FINISHED, finish_cooldown=True,
          mppi_usable=False),
        expect_state='IDLE', expect_finish=None, expect_disarm=True,
        params=mppi, verbose=verbose))

    results.append(scenario(
        "ゴール直後でも /run が false → 即停止",
        s(phase=RaceStatus.PHASE_FINISHED, finish_cooldown=True, run=False),
        expect_state='IDLE', expect_disarm=True, params=mppi,
        verbose=verbose))

    # --- MPPI は local_planner の /plan がふさがっても外さない ---
    results.append(scenario(
        "use_mppi: /plan がふさがっていても MPPI で走る (障害物は MPPI が避ける)",
        s(zone=ZoneState.ZONE_NORMAL, fusion_sources=2, plan=(False, 0.0)),
        expect_controller='mppi', params=mppi, verbose=verbose))

    results.append(scenario(
        "use_mppi: MPPI 不健全かつ /plan がふさがっている → 反応制御へ",
        s(zone=ZoneState.ZONE_NORMAL, fusion_sources=2, plan=(False, 0.0),
          mppi_usable=False),
        expect_controller='lane_follow', params=mppi, verbose=verbose))

    results.append(scenario(
        "use_mppi: MPPI 不健全で /plan が有効 → Pure Pursuit へ縮退",
        s(zone=ZoneState.ZONE_NORMAL, fusion_sources=2, plan=(True, 0.5),
          mppi_usable=False),
        expect_controller='path_follow', ticks=4, params=mppi, verbose=verbose))

    # --- スタック脱出が通常走行より優先されること ---
    results.append(scenario(
        "スタック検出 → 通常路でも脱出へ割り込む",
        s(stuck=True, zone=ZoneState.ZONE_NORMAL),
        expect_controller='recovery', expect_state='RECOVERY',
        verbose=verbose))

    results.append(scenario(
        "スタック検出 → トンネル内でも脱出が優先",
        s(stuck=True, zone=ZoneState.ZONE_TUNNEL),
        expect_controller='recovery', verbose=verbose))

    # --- 駐車 ---
    results.append(scenario(
        "駐車フェーズ・枠の手前に来た → 駐車コントローラ",
        s(phase=RaceStatus.PHASE_PARKING, parking_ready=True),
        expect_controller='parking', expect_state='PARKING',
        verbose=verbose))

    results.append(scenario(
        "駐車フェーズ・まだ枠の手前でない → 通常走行を続ける",
        s(phase=RaceStatus.PHASE_PARKING),
        expect_controller='lane_follow', expect_state='LANE_FOLLOW',
        verbose=verbose))

    results.append(scenario(
        "駐車を引き継いだ後にスタック判定 → 駐車が優先 (バック中の停止を取り違えない)",
        s(phase=RaceStatus.PHASE_PARKING, parking_ready=True, stuck=True),
        expect_controller='parking', verbose=verbose))

    results.append(scenario(
        "駐車完了 → 停止してディスアームを維持",
        s(phase=RaceStatus.PHASE_PARKING, parking_done=True),
        expect_state='PARKED', expect_disarm=True, verbose=verbose))

    results.append(scenario(
        "駐車フェーズ・引き継ぐ前にスタック → 脱出が優先",
        s(phase=RaceStatus.PHASE_PARKING, stuck=True),
        expect_controller='recovery', verbose=verbose))

    # --- ギミック区間 ---
    results.append(scenario(
        "①トンネル → ToF 壁沿い走行",
        s(zone=ZoneState.ZONE_TUNNEL, lane_valid=False),
        expect_controller='wall_follow', expect_state='TUNNEL_TOF',
        verbose=verbose))

    # ⑥矢印ゲートは決勝だけの要素 (予選は仕切りが外れ、矢印は進行方向のみ)。
    # したがってシナリオは決勝モードで与える。
    results.append(scenario(
        "⑥矢印=右 → 右へ寄せて lane_follow",
        s(mode=RaceStatus.MODE_FINAL,
          zone=ZoneState.ZONE_ARROW_GATE, arrow=ArrowSign.DIR_RIGHT),
        expect_controller='lane_follow', expect_state='ARROW_GATE',
        expect_gate=-1, verbose=verbose))

    results.append(scenario(
        "⑥矢印=左 → 左へ寄せる",
        s(mode=RaceStatus.MODE_FINAL,
          zone=ZoneState.ZONE_ARROW_GATE, arrow=ArrowSign.DIR_LEFT),
        expect_gate=+1, verbose=verbose))

    results.append(scenario(
        "⑥矢印不明 → ゲート枝を飛ばして通常走行 (オフセットなし)",
        s(mode=RaceStatus.MODE_FINAL,
          zone=ZoneState.ZONE_ARROW_GATE, arrow=ArrowSign.DIR_UNKNOWN),
        expect_controller='lane_follow', expect_state='LANE_FOLLOW',
        expect_gate=0, verbose=verbose))

    # 予選では矢印が確定していてもゲート枝ごと評価しない。
    # (評価すると狭い道の片側へ寄せてタイムを落とすだけ)
    results.append(scenario(
        "⑥予選では矢印が出ていてもゲートに寄せない",
        s(zone=ZoneState.ZONE_ARROW_GATE, arrow=ArrowSign.DIR_RIGHT),
        expect_gate=0, verbose=verbose))

    results.append(scenario(
        "⑤狭い道 + カメラ有効 → カメラで中心維持",
        s(zone=ZoneState.ZONE_NARROW, lane_valid=True),
        expect_controller='lane_follow', expect_state='NARROW_CAM',
        verbose=verbose))

    results.append(scenario(
        "⑤狭い道 + カメラ無効 → ToF で中心維持",
        s(zone=ZoneState.ZONE_NARROW, lane_valid=False),
        expect_controller='wall_follow', expect_state='NARROW_TOF',
        verbose=verbose))

    results.append(scenario(
        "④低μ/高μ路",
        s(zone=ZoneState.ZONE_MU_CHANGE),
        expect_controller='lane_follow', expect_state='MU_CHANGE',
        verbose=verbose))

    results.append(scenario(
        "⑦でこぼこ道",
        s(zone=ZoneState.ZONE_ROUGH),
        expect_state='ROUGH', verbose=verbose))

    results.append(scenario(
        "②坂道ショートカット",
        s(zone=ZoneState.ZONE_SLOPE),
        expect_state='SLOPE', verbose=verbose))

    results.append(scenario(
        "③ライトかく乱 + カメラ有効",
        s(zone=ZoneState.ZONE_LIGHT_DISTURB, lane_valid=True),
        expect_controller='lane_follow', expect_state='LIGHT_CAM',
        verbose=verbose))

    results.append(scenario(
        "③ライトかく乱 + カメラ破綻 → ToF へ退避",
        s(zone=ZoneState.ZONE_LIGHT_DISTURB, lane_valid=False),
        expect_controller='wall_follow', expect_state='LIGHT_TOF',
        verbose=verbose))

    # --- 決勝の他車回避・追い越し ---
    results.append(scenario(
        "決勝・前方に他車 → 追い越し/追走コントローラ",
        s(mode=RaceStatus.MODE_FINAL, opponent_ahead=True,
          zone=ZoneState.ZONE_NORMAL),
        expect_controller='overtake', expect_state='OVERTAKE',
        verbose=verbose))

    results.append(scenario(
        "予選・前方に他車が見えても → 通常走行 (他車枝は素通り)",
        s(mode=RaceStatus.MODE_QUALIFY, opponent_ahead=True,
          zone=ZoneState.ZONE_NORMAL),
        expect_controller='lane_follow', expect_state='LANE_FOLLOW',
        verbose=verbose))

    results.append(scenario(
        "決勝・他車ありでもスタック → 脱出が優先",
        s(mode=RaceStatus.MODE_FINAL, opponent_ahead=True, stuck=True,
          zone=ZoneState.ZONE_NORMAL),
        expect_controller='recovery', verbose=verbose))

    results.append(scenario(
        "決勝・トンネル内で他車 → トンネルのToF走行が優先 (視界喪失を優先)",
        s(mode=RaceStatus.MODE_FINAL, opponent_ahead=True,
          zone=ZoneState.ZONE_TUNNEL, lane_valid=False),
        expect_controller='wall_follow', expect_state='TUNNEL_TOF',
        verbose=verbose))

    results.append(scenario(
        "決勝・駐車フェーズで他車 → 駐車が優先",
        s(mode=RaceStatus.MODE_FINAL, opponent_ahead=True,
          phase=RaceStatus.PHASE_PARKING, parking_ready=True),
        expect_controller='parking', verbose=verbose))

    # --- 経路計画 (センサフュージョン格子) ---
    results.append(scenario(
        "経路計画が有効 → path_follow で走る (3ティック連続で成立)",
        s(zone=ZoneState.ZONE_NORMAL, plan=(True, 0.30), fusion_sources=2),
        expect_controller='path_follow', expect_state='PLANNED',
        ticks=4, verbose=verbose))

    results.append(scenario(
        "経路計画は 1 ティックだけでは採用しない (ヒステリシス)",
        s(zone=ZoneState.ZONE_NORMAL, plan=(True, 0.30), fusion_sources=2),
        expect_controller='lane_follow', ticks=1, verbose=verbose))

    results.append(scenario(
        "経路が塞がれている → 反応制御 (lane_follow) へ落ちる",
        s(zone=ZoneState.ZONE_NORMAL, plan=(False, 0.0), fusion_sources=2),
        expect_controller='lane_follow', expect_state='LANE_FOLLOW',
        verbose=verbose))

    results.append(scenario(
        "経路はあるがクリアランス不足 → 反応制御へ落ちる",
        s(zone=ZoneState.ZONE_NORMAL, plan=(True, 0.05), fusion_sources=2),
        expect_controller='lane_follow', verbose=verbose))

    results.append(scenario(
        "測距が全滅 (格子が空) → 経路計画を信用しない",
        s(zone=ZoneState.ZONE_NORMAL, plan=(True, 0.30), fusion_sources=0),
        expect_controller='lane_follow', verbose=verbose))

    results.append(scenario(
        "①トンネル + 測距の経路あり → 経路追従で走る (測距主体)",
        s(zone=ZoneState.ZONE_TUNNEL, lane_valid=False,
          plan=(True, 0.30), fusion_sources=2),
        expect_controller='path_follow', expect_state='TUNNEL_PLAN',
        ticks=4, verbose=verbose))

    results.append(scenario(
        "①トンネル + 経路が塞がれた → ToF 壁沿いへ退避",
        s(zone=ZoneState.ZONE_TUNNEL, lane_valid=False,
          plan=(False, 0.0), fusion_sources=2),
        expect_controller='wall_follow', expect_state='TUNNEL_TOF',
        ticks=4, verbose=verbose))

    results.append(scenario(
        "スタックは経路計画より優先",
        s(stuck=True, zone=ZoneState.ZONE_NORMAL,
          plan=(True, 0.30), fusion_sources=2),
        expect_controller='recovery', verbose=verbose))

    results.append(scenario(
        "カメラ全損でも格子と経路があれば path_follow で走れる",
        s(zone=ZoneState.ZONE_NORMAL, lane_valid=False,
          plan=(True, 0.25), fusion_sources=1),
        expect_controller='path_follow', ticks=4, verbose=verbose))

    # --- 通常路とフォールバック ---
    results.append(scenario(
        "通常路 → lane_follow",
        s(zone=ZoneState.ZONE_NORMAL, lane_valid=True),
        expect_controller='lane_follow', expect_state='LANE_FOLLOW',
        verbose=verbose))

    results.append(scenario(
        "カメラ全損 → ToF フォールバック (止まらないこと)",
        s(zone=ZoneState.ZONE_NORMAL, lane_valid=False),
        expect_controller='wall_follow', expect_state='FALLBACK_TOF',
        verbose=verbose))

    # --- 脱出完了後に通常走行へ戻ること ---
    def recovery_then_normal(ctx):
        ctx.stuck = True
        ctx._zone = ZoneState.ZONE_NORMAL

    ctx = FakeContext()
    recovery_then_normal(ctx)
    root = build_tree(ctx)
    tree = py_trees.trees.BehaviourTree(root)
    tree.setup(timeout=1.0)

    ctx.begin_tick(); tree.tick(); ctx.end_tick()
    first = ctx.active_controller
    ctx.recovery_done = True
    ctx.begin_tick(); tree.tick(); ctx.end_tick()   # RunRecovery が SUCCESS
    ctx.begin_tick(); tree.tick(); ctx.end_tick()   # 通常走行へ復帰
    ok = (first == 'recovery' and ctx.active_controller == 'lane_follow')
    print(f"[{'OK  ' if ok else 'FAIL'}] 脱出完了 → 通常走行へ復帰")
    if not ok:
        print(f"         1回目={first!r} 3回目={ctx.active_controller!r}")
    results.append(ok)

    passed = sum(1 for r in results if r)
    print(f"\n=== {passed}/{len(results)} 件成功 ===")
    return 0 if passed == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
