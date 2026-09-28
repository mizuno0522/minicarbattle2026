#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
レース用 BehaviorTree の構築。

設計方針:
  - ルートはリアクティブ Selector (memory=False)。
    毎ティック上から条件を再評価するので、走行中でも「スタックした」
    「3分経過して駐車フェーズに入った」といった事象に即座に反応できる。
  - 上にあるほど優先度が高い。優先度は安全性とペナルティの重さで決めた。
  - ギミック区間ごとに独立した枝を持たせている。
    現状はどの枝も lane_follow / wall_follow のどちらかを選ぶだけだが、
    「この区間だけ別のコントローラを使う」という拡張点として残している。
    たとえば通常路だけ模倣学習コントローラに差し替える場合は、
    NormalDrive の枝の ActivateController を差し替えるだけでよい。

ツリー構造:

  RaceRoot (Selector)
   ├─ 0. FinishCoolDown    ゴール直後 (use_mppi のみ) → 端へ寄せて減速、止まったら 1 へ
   ├─ 1. NotRunning        /run が false または走行終了 → 停止 + ディスアーム
   ├─ 2. ParkingChallenge  決勝3分経過 → 枠の手前 (L1) に来たら駐車 (⑧ +2周、バックで入れる)。
   │                       来るまでは不成立で下へ落ち、通常走行を続ける。引き継いだ後は脱出より上
   ├─ 3. StuckRecovery     スタック検出 → 自動脱出 (⑨ペナルティ回避)
   ├─ 3b. WrongWayTurn     逆向きにされた → 切り返し (逆走は救済の対象)
   └─ 4. RaceDrive (Selector)
        ├─ Tunnel          ①トンネル → 測距の経路計画、ダメなら ToF 壁沿い
        ├─ OvertakeOrFollow 決勝で前方に他車 → 追い越し/追走 (予選では素通り)
        ├─ ArrowGate       ⑥矢印信号 → 指示側へ進路変更 (+0.5周/回)
        ├─ NarrowRoad      ⑤狭い道  → カメラ優先、ダメなら ToF
        ├─ LowMuZone       ④低μ/高μ路
        ├─ RoughRoad       ⑦でこぼこ道
        ├─ SlopeShortcut   ②坂道ショートカット
        ├─ LightDisturb    ③ライトかく乱ゾーン
        ├─ PlannedDrive    フュージョン格子＋経路計画が使えるなら経路追従
        ├─ NormalDrive     通常路 (カメラが有効なら)
        └─ FallbackToF     カメラが使えない時の最終手段
"""

import py_trees

from minicar_msgs.msg import ZoneState

from bt_behaviors import (IsRunning, IsStuck, IsParkingPhase, IsParkingDone, IsParkingReady,
                          IsZone, IsLaneValid, HasArrowDirection, IsFinal,
                          IsOpponentAhead, IsPlanValid, IsFusionHealthy,
                          IsMppiHealthy, IsFinishCooldown,
                          ActivateController, SetGateDirection,
                          RunRecovery, RunParking, StopVehicle, FinishCoolDown,
                          IsTurnaround, RunTurnaround)
from controller_names import (CTRL_LANE_FOLLOW, CTRL_WALL_FOLLOW,
                              CTRL_OVERTAKE, CTRL_PATH_FOLLOW, CTRL_MPPI)


def _seq(name, children):
    """リアクティブ Sequence (memory=False)。条件を毎ティック再評価する。"""
    s = py_trees.composites.Sequence(name=name, memory=False)
    s.add_children(children)
    return s


def _sel(name, children):
    """リアクティブ Selector (memory=False)。"""
    s = py_trees.composites.Selector(name=name, memory=False)
    s.add_children(children)
    return s


def _zone_branch(name, ctx, zone_id, controller, label):
    """区間 → コントローラ の単純な枝。"""
    return _seq(name, [
        IsZone(f"Is{name}", ctx, zone_id),
        ActivateController(f"Drive{name}", ctx, controller, label),
    ])


def _plan_leaf(name, ctx, params, label):
    """
    経路計画で走る枝 (測距主体)。

    フュージョン格子に測距が寄与していて、かつ経路が使えるときだけ成立する。
    成立しなければ Selector の下 (カメラ/ToF の反応制御) に落ちる。

    use_mppi のとき追従器は MPPI になる (台帳 v2: 追従器は 1 つ)。
    MPPI が自己診断で不健全 (solve p95 超過 / N_eff 異常 / 入力欠落) なら
    同じ枝の中で path_follow (Pure Pursuit) に縮退する。どの区間の枝も
    この 1 か所を通るので、追従器の選択は常に 1 点で決まる。
    """
    fusion_ok = IsFusionHealthy(f"IsFusionHealthy{name}", ctx,
                                min_sources=int(params.get('plan_min_sources', 1)))
    if bool(params.get('use_mppi', False)):
        # MPPI は local_planner の /plan を使わない (参照線と局所格子だけで解き、
        # 障害物も自分で避ける)。/plan の有効性で MPPI を外すと、前に他車が
        # いて /plan がふさがった瞬間に反応制御へ落ち、他車や壁に当たっていた
        # (9/27 夜、1 台構成の障害物試験)。/plan は縮退先の Pure Pursuit だけの条件
        return _seq(name, [
            fusion_ok,
            _sel(f"{name}Follower", [
                _seq(f"{name}Mppi", [
                    IsMppiHealthy(f"IsMppiHealthy{name}", ctx),
                    ActivateController(f"Drive{name}Mppi", ctx, CTRL_MPPI, label),
                ]),
                _seq(f"{name}PP", [
                    IsPlanValid(f"IsPlanValid{name}", ctx),
                    ActivateController(f"Drive{name}PP", ctx, CTRL_PATH_FOLLOW,
                                       label + '_PP'),
                ]),
            ]),
        ])
    return _seq(name, [
        fusion_ok,
        IsPlanValid(f"IsPlanValid{name}", ctx),
        ActivateController(f"Drive{name}", ctx, CTRL_PATH_FOLLOW, label),
    ])


def _planner_first(name, ctx, params, zone_id, label_plan, fallbacks,
                   extra_head=None):
    """
    区間の枝を「経路計画 → 反応制御」の順で構成する。

    通常走行の主センサを測距 (LiDAR/ToF/超音波) に置く方針なので、
    どの区間でもまず占有格子の経路計画を試し、ダメなときだけ
    カメラの lane_follow / ToF の wall_follow に落ちる。
    """
    children = [IsZone(f"Is{name}", ctx, zone_id)]
    if extra_head:
        children += extra_head
    select = []
    if bool(params.get('use_planner', True)):
        select.append(_plan_leaf(f"{name}Plan", ctx, params, label_plan))
    select += fallbacks
    children.append(_sel(f"{name}Select", select))
    return _seq(name, children)


def build_tree(ctx, params=None):
    """
    params:
      lane_min_confidence : コリドー検出を信用する最低信頼度
    """
    params = params or {}
    min_conf = float(params.get('lane_min_confidence', 0.25))

    # -----------------------------------------------------------------
    # 1. 走行していない / 終了した → 停止してディスアーム
    # -----------------------------------------------------------------
    not_running = _seq("NotRunning", [
        py_trees.decorators.Inverter(
            name="IsNotRunning",
            child=IsRunning("IsRunning", ctx)),
        StopVehicle("StopIdle", ctx, disarm=True, label='IDLE'),
    ])

    # -----------------------------------------------------------------
    # 2. スタック脱出 (最優先の走行行動)
    #    「3秒以上のスタック」で救済(=ペナルティ)になるため、
    #    通常走行より上に置いて即座に割り込ませる。
    # -----------------------------------------------------------------
    stuck_recovery = _seq("StuckRecovery", [
        IsStuck("IsStuck", ctx),
        RunRecovery("RunRecovery", ctx),
    ])

    # -----------------------------------------------------------------
    # 2b. 逆向きにされたときの切り返し
    #     MPPI は逆向きから自分で向きを戻せない (向きのコストが ±180° で釣り合う)。
    #     脱出の後に置く: 壁に詰まっていればまず脱出し、それでも逆向きなら切り返す。
    # -----------------------------------------------------------------
    wrong_way = _seq("WrongWayTurn", [
        IsTurnaround("IsTurnaround", ctx),
        RunTurnaround("RunTurnaround", ctx),
    ])

    # -----------------------------------------------------------------
    # 3. 駐車チャレンジ (決勝のみ / +2周)
    #    完了後は StopVehicle でディスアームし続ける。
    #    「駐車時、駆動モーターは自律停止していること」への対応。
    # -----------------------------------------------------------------
    parking = _seq("ParkingChallenge", [
        IsParkingPhase("IsParkingPhase", ctx),
        _sel("ParkingSelect", [
            _seq("AlreadyParked", [
                IsParkingDone("IsParkingDone", ctx),
                StopVehicle("HoldParked", ctx, disarm=True, label='PARKED'),
            ]),
            _seq("ParkingManeuver", [
                IsParkingReady("IsParkingReady", ctx),
                RunParking("RunParking", ctx),
            ]),
        ]),
    ])

    # -----------------------------------------------------------------
    # 4. レース走行
    # -----------------------------------------------------------------

    # ① トンネル: 漆黒シートで色が消えるので測距だけで走る。
    #    占有格子 (LiDAR/ToF/超音波) の経路計画を第一候補にし、
    #    ダメなら従来どおり ToF の壁沿い。
    tunnel = _planner_first(
        "Tunnel", ctx, params, ZoneState.ZONE_TUNNEL, 'TUNNEL_PLAN',
        [ActivateController("DriveTunnelToF", ctx, CTRL_WALL_FOLLOW, 'TUNNEL_TOF')])

    # 決勝の他車回避・追い越し。ギミック枝より上に置き、他車を最優先の
    # 走行行動として扱う (承認済みの方針)。予選では IsOpponentAhead が
    # 常に False になるため、この枝は素通りされる。
    overtake = _seq("OvertakeOrFollow", [
        IsOpponentAhead("IsOpponentAhead", ctx,
                        max_distance_m=float(params.get('overtake_distance_m', 1.0))),
        ActivateController("DriveOvertake", ctx, CTRL_OVERTAKE, 'OVERTAKE'),
    ])

    # ⑥ 矢印信号: 指示された側の狭い道へ寄せる (+0.5周/回)
    # 寄せの意図 (SetGateDirection) は先に出しておく。プランナはそれを
    # /behavior/gate_direction 経由で受け取り、経路の終端条件に入れる。
    #
    # IsFinal を先頭に置き、**予選ではこの枝ごと評価しない**。予選には矢印
    # ゲートが無く (仕切りが外れ、矢印は進行方向を示すだけ)、評価すると
    # 狭い道の片側へ寄せてタイムを落とすだけになる。追い越し枝が
    # IsOpponentAhead の中で is_final を見ているのと揃えた。
    arrow_gate = _planner_first(
        "ArrowGate", ctx, params, ZoneState.ZONE_ARROW_GATE, 'ARROW_PLAN',
        [ActivateController("DriveArrowGateCam", ctx,
                            CTRL_LANE_FOLLOW, 'ARROW_GATE')],
        extra_head=[IsFinal("IsFinalArrowGate", ctx),
                    HasArrowDirection("HasArrowDirection", ctx),
                    SetGateDirection("SetGateDirection", ctx)])

    # ⑤ 狭い道: カメラが効いていればカメラ、ダメなら左右 ToF で中心維持
    narrow = _planner_first(
        "Narrow", ctx, params, ZoneState.ZONE_NARROW, 'NARROW_PLAN',
        [_seq("NarrowByCamera", [
            IsLaneValid("IsLaneValidNarrow", ctx, min_conf),
            ActivateController("DriveNarrowCam", ctx,
                               CTRL_LANE_FOLLOW, 'NARROW_CAM'),
         ]),
         ActivateController("DriveNarrowToF", ctx,
                            CTRL_WALL_FOLLOW, 'NARROW_TOF')])

    # ④ 低μ/高μ路: 減速とトラクション制御は
    #    lane_follow_controller / cmd_arbiter が SurfaceState を見て行う。
    #    ここでは区間を明示して状態を可視化する。
    low_mu = _planner_first(
        "LowMuZone", ctx, params, ZoneState.ZONE_MU_CHANGE, 'MU_PLAN',
        [ActivateController("DriveLowMuCam", ctx, CTRL_LANE_FOLLOW, 'MU_CHANGE')])

    # ⑦ でこぼこ道: 画像がぶれるので減速 + 操舵を鈍らせる
    rough = _planner_first(
        "RoughRoad", ctx, params, ZoneState.ZONE_ROUGH, 'ROUGH_PLAN',
        [ActivateController("DriveRoughCam", ctx, CTRL_LANE_FOLLOW, 'ROUGH')])

    # ② 坂道ショートカット
    slope = _planner_first(
        "SlopeShortcut", ctx, params, ZoneState.ZONE_SLOPE, 'SLOPE_PLAN',
        [ActivateController("DriveSlopeCam", ctx, CTRL_LANE_FOLLOW, 'SLOPE')])

    # ③ ライトかく乱ゾーン: 色検出が生きていればカメラ、破綻したら ToF
    light = _planner_first(
        "LightDisturb", ctx, params, ZoneState.ZONE_LIGHT_DISTURB, 'LIGHT_PLAN',
        [_seq("LightByCamera", [
            IsLaneValid("IsLaneValidLight", ctx, min_conf + 0.1),
            ActivateController("DriveLightCam", ctx,
                               CTRL_LANE_FOLLOW, 'LIGHT_CAM'),
         ]),
         ActivateController("DriveLightToF", ctx,
                            CTRL_WALL_FOLLOW, 'LIGHT_TOF')])

    # 経路計画による走行。
    # sensor_fusion のローカル占有格子 (LiDAR+ToF+超音波+カメラ) の上で
    # local_planner が引いた経路を Pure Pursuit で追う。反応制御と違い、
    # 斜めに張り出した障害物や他車を「当たる前に」避けられる。
    # 計画が古い / 塞がっている / 測距が全滅している場合は下の枝に譲る。
    planned = _plan_leaf("PlannedDrive", ctx, params, 'PLANNED')

    # 通常路: ここが将来 ML コントローラに差し替わる拡張点
    normal = _seq("NormalDrive", [
        IsLaneValid("IsLaneValid", ctx, min_conf),
        ActivateController("DriveLane", ctx,
                           CTRL_LANE_FOLLOW, 'LANE_FOLLOW'),
    ])

    # 最終手段: カメラが全く使えない状態でも走り続ける。
    # 止まると 3 秒で救済扱いになるため、必ず何かを出力する枝を最後に置く。
    fallback = ActivateController("FallbackToF", ctx,
                                  CTRL_WALL_FOLLOW, 'FALLBACK_TOF')

    # use_mppi のとき追い越しは MPPI + 幅ゲート (overtake_gate) が受け持つ
    # (UC7: 判断層が横オフセット 1 本を渡し、MPPI が他車カプセルで避ける)。
    # 専用コントローラへの切替は「場面で方式を切る」設計なので既定で外す。
    via_mppi = bool(params.get('use_mppi', False)) and \
        bool(params.get('overtake_via_mppi', True))
    drive_branches = [tunnel] + ([] if via_mppi else [overtake]) + \
        [arrow_gate, narrow, low_mu, rough, slope, light]
    if bool(params.get('use_planner', True)):
        # ギミック枝の下、反応制御の上。ギミック区間は詰めた既存の挙動を
        # 残しつつ、周回の大半を占める通常路を経路計画に任せる。
        drive_branches.append(planned)
    drive_branches += [normal, fallback]

    race_drive = _sel("RaceDrive", drive_branches)

    # -----------------------------------------------------------------
    # 0. ゴール後の減速 (use_mppi のみ)
    #    その場で止めると後続車に追突される (9/27 の 2 台レースで実際に起きた)。
    #    MPPI で端へ寄せながら減速し、止まったら NotRunning でディスアームする。
    #    MPPI が不健全なら従来どおり即停止 (Pure Pursuit は端への寄せを知らない)。
    # -----------------------------------------------------------------
    top = []
    if bool(params.get('use_mppi', False)):
        top.append(_seq("FinishCoolDown", [
            IsFinishCooldown("IsFinishCooldown", ctx),
            IsMppiHealthy("IsMppiHealthyFinish", ctx),
            FinishCoolDown("RunFinishCoolDown", ctx),
        ]))

    root = _sel("RaceRoot", top + [
        not_running,
        # ✎ 2026-09-28: 駐車は脱出・切り返しより上。引き継いだ後のバック (北向き = ルートと 90 度) や
        # 止まって舵を切る間を、逆走・スタックと取り違えて割り込まれないように。
        # 引き継ぐまでは IsParkingReady が不成立で、下の脱出・通常走行へ落ちる
        parking,
        stuck_recovery,
        wrong_way,
        race_drive,
    ])
    return root
