#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
py_trees の Behaviour 実装。ROS には直接触らず BTContext 経由で動く。

条件ノード (Condition) は SUCCESS/FAILURE を返すだけで副作用を持たない。
行動ノード (Action) は RUNNING を返し続け、完了時に SUCCESS を返す。
この分離を守ることで、リアクティブ Selector (memory=False) が
毎ティック条件を再評価しても意図しない状態遷移が起きない。
"""

import py_trees
from py_trees.common import Status

from minicar_msgs.msg import RaceStatus, ArrowSign, DriveCommand

from controller_names import (CTRL_RECOVERY, CTRL_PARKING, CTRL_NONE, CTRL_MPPI,
                              CTRL_TURNAROUND)


# =====================================================================
# 条件ノード
# =====================================================================
class Condition(py_trees.behaviour.Behaviour):
    """条件ノードの基底。check() が True なら SUCCESS。"""

    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx

    def check(self) -> bool:
        raise NotImplementedError

    def update(self):
        return Status.SUCCESS if self.check() else Status.FAILURE


class IsRunning(Condition):
    """/run が True かつレースが終了していない。"""

    def check(self):
        if not self.ctx.run:
            return False
        return self.ctx.race_phase not in (RaceStatus.PHASE_IDLE,
                                           RaceStatus.PHASE_FINISHED)


class IsStuck(Condition):
    """スタック検出。3 秒の救済ラインより早く発火する。"""

    def check(self):
        return self.ctx.stuck


class IsTurnaround(Condition):
    """逆向きにされて切り返し中か (bt_context が wrong_way の継続で立てて保持する)。"""

    def check(self):
        return bool(getattr(self.ctx, 'turnaround', False))


class IsParkingPhase(Condition):
    """決勝の 3 分経過後、駐車チャレンジのフェーズか。"""

    def check(self):
        return self.ctx.race_phase == RaceStatus.PHASE_PARKING


class IsOpponentAhead(Condition):
    """
    決勝ラウンドで前方に他車が安定検出されているか。

    予選 (1台走行) では is_final が False なので常に FALSE になり、
    追い越し枝は評価されず従来どおりの走行になる。
    """

    def __init__(self, name, ctx, max_distance_m=1.0):
        super().__init__(name, ctx)
        self.max_distance_m = max_distance_m

    def check(self):
        if not self.ctx.is_final:
            return False
        if not self.ctx.opponent_ahead:
            return False
        opp = self.ctx.opponent
        return opp is not None and opp.distance_m <= self.max_distance_m


class IsFinishCooldown(Condition):
    """走行中にゴールした直後で、まだ減速し終えていないか。"""

    def check(self):
        return self.ctx.finish_cooldown


class IsZone(Condition):
    """指定した区間にいるか。"""

    def __init__(self, name, ctx, zone_id):
        super().__init__(name, ctx)
        self.zone_id = zone_id

    def check(self):
        return self.ctx.zone_id == self.zone_id


class IsLaneValid(Condition):
    """カメラのコリドー検出が有効か。"""

    def __init__(self, name, ctx, min_confidence=0.25):
        super().__init__(name, ctx)
        self.min_confidence = min_confidence

    def check(self):
        if not self.ctx.lane_valid:
            return False
        return self.ctx.lane.confidence >= self.min_confidence


class IsPlanValid(Condition):
    """
    ローカル経路計画を使ってよいか。

    判定そのもの (鮮度・クリアランス・ヒステリシス) は BTContext が
    1 ティックに 1 回だけ更新する。ツリーの複数の枝 (通常路/トンネル/
    狭い道/矢印ゲート) が同じ判定を見る必要があるため、状態を
    条件ノード側に持たせると枝ごとにずれてしまう。
    """

    def check(self):
        return bool(self.ctx.plan_usable)


class IsMppiHealthy(Condition):
    """
    MPPI の自己診断 (/mppi/healthy) が True で、途絶していないか。

    solve p95 超過・N_eff 異常・入力欠落を MPPI 自身が検出して False を
    出す。ここが不成立だと同じ枝の path_follow (Pure Pursuit) に落ちる
    = 縮退運転。判定そのものは BTContext.mppi_usable が一元管理する。
    """

    def check(self):
        return bool(self.ctx.mppi_usable)


class IsFusionHealthy(Condition):
    """
    フュージョンが測距を持っているか (格子が空でないか)。

    センサが全滅していると格子は「全部空き」になり、経路計画は
    どこでも通れると答えてしまう。寄与したセンサ数で歯止めをかける。
    """

    def __init__(self, name, ctx, min_sources=1):
        super().__init__(name, ctx)
        self.min_sources = int(min_sources)

    def check(self):
        if not self.ctx.fusion_fresh:
            return False
        return self.ctx.fusion.range_sources >= self.min_sources


class IsFinal(Condition):
    """決勝ラウンドか。

    予選には⑥矢印信号ゲートが無い (仕切りが外され、矢印は進行方向を示すだけ)
    ので、予選では矢印の枝ごと評価しない。評価してしまうと、寄せの指示が出て
    狭い道の片側へ振られ、タイムを落とすだけになる。
    追い越し枝が IsOpponentAhead の中で is_final を見ているのと同じ考え方。
    """

    def check(self):
        return self.ctx.is_final


class HasArrowDirection(Condition):
    """矢印信号の左右が確定しているか。"""

    def check(self):
        return self.ctx.arrow_direction != ArrowSign.DIR_UNKNOWN


class IsSurface(Condition):
    def __init__(self, name, ctx, surface_id):
        super().__init__(name, ctx)
        self.surface_id = surface_id

    def check(self):
        s = self.ctx.surface
        return s is not None and s.surface == self.surface_id


# =====================================================================
# 行動ノード
# =====================================================================
class ActivateController(py_trees.behaviour.Behaviour):
    """
    指定コントローラをアクティブにして RUNNING を返し続ける。

    走行そのものは終わりのない行動なので SUCCESS は返さない。
    親のリアクティブ Selector が、より優先度の高い条件が成立した時点で
    このノードを interrupt する。
    """

    def __init__(self, name, ctx, controller, state_label=None):
        super().__init__(name)
        self.ctx = ctx
        self.controller = controller
        self.state_label = state_label or name

    def update(self):
        self.ctx.set_controller(self.controller)
        self.ctx.publish_state(self.state_label)
        return Status.RUNNING

    def terminate(self, new_status):
        # ここでコントローラを止める必要はない。
        # 次のティックで別ノードが set_controller() を呼ぶため。
        pass


class SetGateDirection(py_trees.behaviour.Behaviour):
    """
    矢印信号(⑥)の指示に従って、寄せる側を lane_follow_controller に伝える。

    矢印が「右」なら右側の狭い道を通るので、コリドー中心から右へオフセットする。
    決勝ではこれで +0.5周/回 のボーナスが狙える。
    条件ノードではなく行動ノードなので、必ず HasArrowDirection の後ろに置く。
    """

    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx
        self._last = None

    def update(self):
        d = self.ctx.arrow_direction
        if d == ArrowSign.DIR_LEFT:
            value = +1
        elif d == ArrowSign.DIR_RIGHT:
            value = -1
        else:
            value = 0

        if value != self._last:
            where = '左' if value > 0 else '右' if value < 0 else '直進(中央)'
            self.ctx.node.get_logger().info(f"矢印ゲート: {where}へ進路を決定")
            self._last = value

        self.ctx.set_gate_direction(value)
        return Status.SUCCESS


class FinishCoolDown(py_trees.behaviour.Behaviour):
    """
    ゴール後、MPPI で端へ寄せながら減速する。止まったら上の条件が外れ、
    NotRunning の StopVehicle (ディスアーム) に移る。
    """

    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        self.ctx.set_controller(CTRL_MPPI)
        self.ctx.set_finish_cooldown(self.ctx.finish_side)
        self.ctx.publish_state('FINISH_COOLDOWN')
        return Status.RUNNING


class IsParkingReady(Condition):
    """
    駐車を引き継いでよいか (parking_controller が /behavior/parking_ready で出す)。
    駐車のフェーズに入っても、枠の手前 (L1 を東へ) に来るまでは通常走行 (MPPI) で走る。
    駐車に入った瞬間の位置はコースのどこでもあり得るので、駐車の低速で回ると 1 分に間に合わない。
    一度引き継いだら、完了まで True のまま。
    """

    def check(self):
        return self.ctx.parking_ready


class IsParkingDone(Condition):
    """駐車が完了しているか。"""

    def check(self):
        return self.ctx.parking_done


class RunRecovery(py_trees.behaviour.Behaviour):
    """
    スタック脱出。recovery_controller が完了を通知するまで RUNNING。

    完了したらスタック状態をクリアして SUCCESS を返す。
    親が Sequence なので、SUCCESS 後は次ティックで IsStuck が False になり
    通常走行へ戻る。
    """

    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx

    def initialise(self):
        self.ctx.recovery_done = False

    def update(self):
        self.ctx.set_controller(CTRL_RECOVERY)
        self.ctx.publish_state('RECOVERY')
        if self.ctx.recovery_done:
            self.ctx.clear_stuck()
            return Status.SUCCESS
        return Status.RUNNING


class RunTurnaround(py_trees.behaviour.Behaviour):
    """切り返し。turnaround_controller が完了を通知するまで RUNNING。"""

    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx

    def initialise(self):
        self.ctx.turnaround_done = False

    def update(self):
        self.ctx.set_controller(CTRL_TURNAROUND)
        self.ctx.publish_state('TURNAROUND')
        if self.ctx.turnaround_done:
            self.ctx.clear_turnaround()
            return Status.SUCCESS
        return Status.RUNNING


class RunParking(py_trees.behaviour.Behaviour):
    """
    駐車チャレンジ。完了したら SUCCESS を返し、以降は StopVehicle に委ねる。
    """

    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx

    def update(self):
        self.ctx.set_controller(CTRL_PARKING)
        self.ctx.publish_state('PARKING')
        if self.ctx.parking_done:
            return Status.SUCCESS
        return Status.RUNNING


class StopVehicle(py_trees.behaviour.Behaviour):
    """
    停止して ESC をディスアームする。

    「駐車時、駆動モーターは自律停止していること (持ち上げ確認実施)」
    に対応するため、単に速度 0 を出すのではなく disarm を立てる。
    """

    def __init__(self, name, ctx, disarm=True, label='STOP'):
        super().__init__(name)
        self.ctx = ctx
        self.disarm = disarm
        self.label = label

    def update(self):
        cmd = DriveCommand()
        cmd.priority = 250          # 停止は常に最優先
        cmd.use_raw_throttle = True
        cmd.throttle_norm = 0.0
        cmd.steer_norm = 0.0
        cmd.brake = True
        cmd.disarm = self.disarm
        self.ctx.set_controller(CTRL_NONE)
        self.ctx.publish_drive(cmd)
        self.ctx.publish_state(self.label)
        return Status.RUNNING


class LogOnce(py_trees.behaviour.Behaviour):
    """区間に入った瞬間だけログを出す (デバッグ用、常に SUCCESS)。"""

    def __init__(self, name, ctx, message):
        super().__init__(name)
        self.ctx = ctx
        self.message = message
        self._logged = False

    def initialise(self):
        self._logged = False

    def update(self):
        if not self._logged:
            self.ctx.node.get_logger().info(self.message)
            self._logged = True
        return Status.SUCCESS
