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
   ├─ 1. NotRunning        /run が false または走行終了 → 停止 + ディスアーム
   ├─ 2. StuckRecovery     スタック検出 → 自動脱出 (⑨ペナルティ回避)
   ├─ 3. ParkingChallenge  決勝3分経過 → 駐車 (⑧ +2周)
   └─ 4. RaceDrive (Selector)
        ├─ Tunnel          ①トンネル → ToF 壁沿い走行
        ├─ OvertakeOrFollow 決勝で前方に他車 → 追い越し/追走 (予選では素通り)
        ├─ ArrowGate       ⑥矢印信号 → 指示側へ進路変更 (+0.5周/回)
        ├─ NarrowRoad      ⑤狭い道  → カメラ優先、ダメなら ToF
        ├─ LowMuZone       ④低μ/高μ路
        ├─ RoughRoad       ⑦でこぼこ道
        ├─ SlopeShortcut   ②坂道ショートカット
        ├─ LightDisturb    ③ライトかく乱ゾーン
        ├─ NormalDrive     通常路 (カメラが有効なら)
        └─ FallbackToF     カメラが使えない時の最終手段
"""

import py_trees

from minicar_msgs.msg import ZoneState

from bt_behaviors import (IsRunning, IsStuck, IsParkingPhase, IsParkingDone,
                          IsZone, IsLaneValid, HasArrowDirection,
                          IsOpponentAhead,
                          ActivateController, SetGateDirection,
                          RunRecovery, RunParking, StopVehicle)
from controller_names import (CTRL_LANE_FOLLOW, CTRL_WALL_FOLLOW,
                              CTRL_OVERTAKE)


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
            RunParking("RunParking", ctx),
        ]),
    ])

    # -----------------------------------------------------------------
    # 4. レース走行
    # -----------------------------------------------------------------

    # ① トンネル: 漆黒シートで色が消えるので ToF の壁沿いに切り替える
    tunnel = _zone_branch("Tunnel", ctx, ZoneState.ZONE_TUNNEL,
                          CTRL_WALL_FOLLOW, 'TUNNEL_TOF')

    # 決勝の他車回避・追い越し。ギミック枝より上に置き、他車を最優先の
    # 走行行動として扱う (承認済みの方針)。予選では IsOpponentAhead が
    # 常に False になるため、この枝は素通りされる。
    overtake = _seq("OvertakeOrFollow", [
        IsOpponentAhead("IsOpponentAhead", ctx,
                        max_distance_m=float(params.get('overtake_distance_m', 1.0))),
        ActivateController("DriveOvertake", ctx, CTRL_OVERTAKE, 'OVERTAKE'),
    ])

    # ⑥ 矢印信号: 指示された側の狭い道へ寄せる (+0.5周/回)
    arrow_gate = _seq("ArrowGate", [
        IsZone("IsArrowGate", ctx, ZoneState.ZONE_ARROW_GATE),
        HasArrowDirection("HasArrowDirection", ctx),
        SetGateDirection("SetGateDirection", ctx),
        ActivateController("DriveArrowGate", ctx,
                           CTRL_LANE_FOLLOW, 'ARROW_GATE'),
    ])

    # ⑤ 狭い道: カメラが効いていればカメラ、ダメなら左右 ToF で中心維持
    narrow = _seq("NarrowRoad", [
        IsZone("IsNarrow", ctx, ZoneState.ZONE_NARROW),
        _sel("NarrowSelect", [
            _seq("NarrowByCamera", [
                IsLaneValid("IsLaneValidNarrow", ctx, min_conf),
                ActivateController("DriveNarrowCam", ctx,
                                   CTRL_LANE_FOLLOW, 'NARROW_CAM'),
            ]),
            ActivateController("DriveNarrowToF", ctx,
                               CTRL_WALL_FOLLOW, 'NARROW_TOF'),
        ]),
    ])

    # ④ 低μ/高μ路: 減速とトラクション制御は
    #    lane_follow_controller / cmd_arbiter が SurfaceState を見て行う。
    #    ここでは区間を明示して状態を可視化する。
    low_mu = _zone_branch("LowMuZone", ctx, ZoneState.ZONE_MU_CHANGE,
                          CTRL_LANE_FOLLOW, 'MU_CHANGE')

    # ⑦ でこぼこ道: 画像がぶれるので減速 + 操舵を鈍らせる
    rough = _zone_branch("RoughRoad", ctx, ZoneState.ZONE_ROUGH,
                         CTRL_LANE_FOLLOW, 'ROUGH')

    # ② 坂道ショートカット
    slope = _zone_branch("SlopeShortcut", ctx, ZoneState.ZONE_SLOPE,
                         CTRL_LANE_FOLLOW, 'SLOPE')

    # ③ ライトかく乱ゾーン: 色検出が生きていればカメラ、破綻したら ToF
    light = _seq("LightDisturb", [
        IsZone("IsLightDisturb", ctx, ZoneState.ZONE_LIGHT_DISTURB),
        _sel("LightSelect", [
            _seq("LightByCamera", [
                IsLaneValid("IsLaneValidLight", ctx, min_conf + 0.1),
                ActivateController("DriveLightCam", ctx,
                                   CTRL_LANE_FOLLOW, 'LIGHT_CAM'),
            ]),
            ActivateController("DriveLightToF", ctx,
                               CTRL_WALL_FOLLOW, 'LIGHT_TOF'),
        ]),
    ])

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

    race_drive = _sel("RaceDrive", [
        tunnel, overtake, arrow_gate, narrow, low_mu, rough, slope, light,
        normal, fallback,
    ])

    root = _sel("RaceRoot", [
        not_running,
        stuck_recovery,
        parking,
        race_drive,
    ])
    return root
