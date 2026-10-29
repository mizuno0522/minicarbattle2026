#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BehaviorTree と ROS の橋渡し。

py_trees の Behaviour は ROS を直接触らず、この BTContext 経由で
  - 最新のセンサ/推定結果を読む
  - アクティブなコントローラを切り替える
  - 直接の走行指令を出す
を行う。ROS 依存を 1 箇所に閉じ込めることで、
ツリーのロジックだけを単体テストできるようにしている。

スタック検出もここに置いている。
レギュレーションでは「3秒以上のスタック(前後進の繰り返し)」で救済扱いになり
ペナルティが付くため、それよりかなり早い段階 (既定 0.8 秒) で検出して
BT にスタック脱出へ分岐させる。
"""

import math
import time
from collections import deque

from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Bool, String, Int8, Float32, Float32MultiArray
from sensor_msgs.msg import Range, Imu
from nav_msgs.msg import Odometry

from minicar_msgs.msg import (LaneInfo, ArrowSign, SurfaceState, ZoneState,
                              RaceStatus, ParkingTarget, DriveCommand,
                              VehicleStatus, OpponentInfo, PlanStatus,
                              FusionState)


class BTContext:
    """ツリーが参照する状態と、ツリーが起こすアクションの窓口。"""

    def __init__(self, node):
        self.node = node
        self.log = node.get_logger()

        # ---------------- パラメータ ----------------
        d = node.declare_parameter
        d('stuck_speed_threshold', 0.08)       # [m/s] これ未満なら動いていない
        d('stuck_time_s', 0.8)                 # 救済ライン 3.0s よりかなり早く
        d('stuck_cmd_threshold', 0.20)         # 指令速度がこれ以上なのに動かない
        d('stuck_position_window_s', 1.6)
        d('stuck_position_delta_m', 0.06)
        d('oscillation_window_s', 2.0)
        d('oscillation_count', 4)              # 前後進の反転回数
        # 位置窓内でこの距離以上前進していれば「実際に走れている」とみなし、
        # スロットル符号の揺れ(急減速時のPI/トラクション制御)による
        # 見かけ上の振動スタック誤検出を抑える。低μ区間や発進直後の誤発火対策。
        d('progress_min_delta_m', 0.20)
        # 脱出 (後退) を終えた後は、前へ動き出すまで判定B の位置窓を始めない (この秒数が上限。0 で無効)。
        # ✎ 2026-10-29 実機: 後退を終えた時点ではまだ後ろへ惰性で動いていて (実速度 -0.8 m/s)、その後の前進が
        # 惰性の後退を打ち消し、1.6 s 窓の正味の移動が 0.05 m 未満になって再び no_progress → 後退、を 3 回くり返し、
        # 後退だけで約 7 m 下がって反対側の壁に当たった。動き出さないままなら判定A/D が拾う
        d('post_recovery_forward_wait_s', 1.5)
        d('data_timeout_s', 0.6)
        # MPPI の「不健全」がこれだけ続いたら縮退する (✎ 2026-10-02、N1)。矢印ゲートに入る瞬間 (参照線の作り直し) に 1 回だけ
        # 不健全が出て、判断の 8% で 0.2 s だけ PP へ切り替わっていた。MPPI 自身の本当の不健全 (計算の遅れなど) は 2 s 続く
        d('mppi_unhealthy_grace_s', 0.3)
        # 他車追走中はスタック発火をこの秒数だけ遅らせる
        d('opponent_stuck_grace_s', 1.2)
        # 指令速度に関係なく「走行中なのに止まったまま」を掴む。
        # cmd_arbiter は前方が近いと速度上限を 0 まで絞るので、
        # 壁に鼻先を付けた状態だと「指令も 0・実速度も 0」になり、
        # 指令ベースのスタック判定では永久に検出できない。
        d('deadlock_time_s', 2.0)
        # スタート直後は「まだ動いていない」のが正常なので、判定Dは
        # 一度でも動き出すまで (または下記の猶予が過ぎるまで) 抑える。
        # 抑えないと、レース開始 2 秒後に必ず脱出動作へ入り、脱出と
        # 通常走行が 2Hz で入れ替わって前にも後ろにも進まなくなる
        # (実測: 起動直後に毎回スタック検出、M-05 では救済に発展)。
        d('deadlock_start_grace_s', 4.0)
        # --- 判定E: IMU の衝撃で壁への衝突を拾う (2026-09-27) ---
        # 壁に当たったまま駆動し続けるとモーターがストールして焼けるので、
        # 速度が落ちて判定A/D が立つ (0.8〜2 s) のを待たず、衝撃の瞬間に
        # 脱出 (後退) へ入る。0 で無効。実機は /imu/vibration_rms を見て、
        # ⑦でこぼこの振動より十分高い値にすること。
        d('collision_accel_th', 20.0)      # [m/s^2] 水平加速度 |a_xy| の閾値
        d('collision_min_speed', 0.4)      # [m/s] 直前 0.5 s に出ていた速度がこれ以上
        d('collision_cooldown_s', 2.0)     # 脱出完了後、再発火を抑える時間
        # --- 脱出中はスタック状態を保持する (2026-09-28 ゴースト B3) ---
        # 判定は毎ティック作り直すので、脱出を始めると入力が変わって解ける:
        # 判定E は衝撃の 1 ティックだけ、判定A/B は脱出の PRESET (指令 0) で、
        # 判定D は後退で速度が出た瞬間に False になる。保持しないと脱出が
        # 0.1 s で打ち切られ、後退に入れないまま壁際で自動復帰をくり返した。
        # 解くのは脱出の完了 (clear_stuck)・走行停止・この上限のとき。
        # 上限は recovery_controller の total_timeout_s (6.0 s) より長くし、
        # 通常は脱出側のタイムアウト (完了を返す) が先に効くようにする。
        d('stuck_latch_max_s', 7.0)
        # 他の車の後ろで待っている間 (MPPI の /mppi/follow_state) はスタック判定 A〜D を止める (衝突 E は止めない)。
        # ✎ 2026-09-28: ⑤狭い道で前の車の後ろで少し待つと、止まったままの判定 D でスタックとして後退していた
        d('follow_suppress_max_s', 12.0)   # 止める上限 (前の車が動かないまま待ち続けない)
        d('follow_timeout_s', 0.5)
        d('follow_hold_s', 1.5)            # 後ろにつくが途切れても、この間は続いているとみなす (近いと LiDAR から見えなくなる)
        # ⑤狭い道で前の車が止まったまま動かないとき、下がってもう一方の車線へ入り直す
        d('narrow_block_wait_s', 4.0)      # 前の車も自分も止まったままこれだけ続いたら
        d('narrow_block_box', [2.6, 4.7, 7.8, 6.1])   # 狭い道とその手前 (x0, y0, x1, y1)
        d('narrow_divider_y', 5.40)        # 仕切りの y (北 = 右の車線 = 本線、南 = 左の車線 = 分岐)
        d('narrow_reentry_x', 6.5)         # ここ (後軸) まで下がれば、仕切りの先端 (x 4.96) の手前で車線を移れる
        d('narrow_back_max_m', 2.5)
        d('narrow_latch_s', 12.0)          # 入り直しの長い後退の間は脱出を保持する上限を延ばす
        # --- 逆向きにされたときの切り返し (2026-09-28) ---
        # route_guide が「ルートの接線と車の向きが 90 度超ずれている」(wrong_way) を
        # この時間続けて出したら、切り返し (turnaround_controller) に入る。
        # MPPI は逆向きから自分で向きを戻せず、逆走したまま走り続ける (逆走は救済の対象)。
        # ルートから離れすぎているとき (自己位置が怪しい) は入らない。
        d('wrong_way_time_s', 0.7)
        d('wrong_way_max_offset_m', 0.6)   # /route/status の clearance_m (ルートまでの距離)
        d('turnaround_max_s', 10.0)        # turnaround_controller の total_timeout_s (8 s) より長く
        d('turnaround_cooldown_s', 3.0)
        # --- 経路計画を使ってよいかの判定 (ヒステリシス付き) ---
        # 格子はセンサノイズで毎フレーム少し変わるので、素で判定すると
        # path_follow と反応制御が 10Hz で入れ替わり、そのたびに
        # コントローラが再起動して走りが乱れる。ツリーの複数の枝が同じ
        # 判定を参照するので、状態はここ (ctx) に 1 つだけ持つ。
        d('plan_min_clearance_m', 0.10)
        d('plan_on_ticks', 3)
        d('plan_off_ticks', 6)
        # --- ゴール後の減速と端への寄せ ---
        # 走行中にゴールしたら、その場で止めずに MPPI で端へ寄せながら減速し、
        # 止まってからディスアームする (止まった車に後続車が追突した: 9/27)。
        d('finish_side', 0)                 # +1 左 / -1 右 / 0 自動 (MPPI が決める)
        d('finish_stop_speed', 0.12)        # [m/s] これ未満になったら停止・ディスアーム
        d('finish_min_s', 0.5)              # 減速を始めてからこれ以上は続ける
        d('finish_max_s', 5.0)              # これを超えたら速度に関係なく停止

        g = node.get_parameter
        self.stuck_speed_th = float(g('stuck_speed_threshold').value)
        self.stuck_time = float(g('stuck_time_s').value)
        self.stuck_cmd_th = float(g('stuck_cmd_threshold').value)
        self.pos_window = float(g('stuck_position_window_s').value)
        self.pos_delta = float(g('stuck_position_delta_m').value)
        self.osc_window = float(g('oscillation_window_s').value)
        self.osc_count = int(g('oscillation_count').value)
        self.progress_delta = float(g('progress_min_delta_m').value)
        self.post_recovery_fwd_wait = float(g('post_recovery_forward_wait_s').value)
        self._await_fwd_until = 0.0
        self.data_timeout = float(g('data_timeout_s').value)
        self.mppi_grace = float(g('mppi_unhealthy_grace_s').value)
        self._mppi_bad_since = None
        self.opponent_stuck_grace = float(g('opponent_stuck_grace_s').value)
        self.deadlock_time = float(g('deadlock_time_s').value)
        self._deadlock_since = None
        self.deadlock_start_grace = float(g('deadlock_start_grace_s').value)
        self.collision_th = float(g('collision_accel_th').value)
        self.collision_min_speed = float(g('collision_min_speed').value)
        self.collision_cooldown = float(g('collision_cooldown_s').value)
        self.stuck_latch_max = float(g('stuck_latch_max_s').value)
        self._latch_cur = self.stuck_latch_max
        self.follow_suppress_max = float(g('follow_suppress_max_s').value)
        self.follow_timeout = float(g('follow_timeout_s').value)
        self.follow_hold = float(g('follow_hold_s').value)
        self._follow_last_t = -1e9
        self.narrow_wait = float(g('narrow_block_wait_s').value)
        self.narrow_box = [float(v) for v in g('narrow_block_box').value]
        self.narrow_div_y = float(g('narrow_divider_y').value)
        self.narrow_reentry_x = float(g('narrow_reentry_x').value)
        self.narrow_back_max = float(g('narrow_back_max_m').value)
        self.narrow_latch = float(g('narrow_latch_s').value)
        self.follow = None                 # (後ろにつく, 前の車の速度, 車間, 受信時刻)
        self._follow_since = None
        self._nblock_since = None
        self._stuck_since = None         # 脱出に入った時刻 (保持の上限用)
        self.wrong_way_time = float(g('wrong_way_time_s').value)
        self.wrong_way_max_offset = float(g('wrong_way_max_offset_m').value)
        self.turnaround_max = float(g('turnaround_max_s').value)
        self.turnaround_cooldown = float(g('turnaround_cooldown_s').value)
        self.route = None
        self.route_time = 0.0
        self._wrong_since = None
        self.turnaround = False          # 切り返し中 (保持)
        self.turnaround_done = False
        self._turn_since = None
        self._turn_ready_t = 0.0
        self._imu_peak = 0.0             # 前ティック以降の水平加速度の最大値
        self._imu_peak_all = 0.0         # 走行中の最大値 (閾値決めの目安ログ用)
        self._speed_hist = deque()       # (t, |v|) 直前 0.5 s
        self._collision_ready_t = 0.0    # この時刻まで判定E を抑える
        self.collision_accel = 0.0       # 発火時の加速度
        self._racing_since = None
        self._ever_moved = False
        self._started_prev = False
        self.finish_side = int(g('finish_side').value)
        self.finish_stop_speed = float(g('finish_stop_speed').value)
        self.finish_min_s = float(g('finish_min_s').value)
        self.finish_max_s = float(g('finish_max_s').value)
        self._finished_at = None         # 走行中にゴールした時刻 (monotonic)
        self._finish_done = False        # 減速が終わった (以後は停止のまま)
        self.plan_min_clearance = float(g('plan_min_clearance_m').value)
        self.plan_on_ticks = int(g('plan_on_ticks').value)
        self.plan_off_ticks = int(g('plan_off_ticks').value)
        self.plan_usable = False
        self._plan_ok_n = 0
        self._plan_ng_n = 0
        # MPPI の自己診断 (/mppi/healthy)。False または途絶で
        # path_follow (Pure Pursuit) へ縮退する。
        self.mppi_health = False
        self.mppi_health_time = 0.0

        # ---------------- 最新データ ----------------
        self.run = False
        self.lane = None
        self.lane_time = 0.0
        self.arrow = None
        self.surface = None
        self.zone = None
        self.race = None
        self.parking = None
        self.vehicle = None
        self.opponent = None
        self.opponent_time = 0.0
        self.plan = None
        self.plan_time = 0.0
        self.fusion = None
        self.fusion_time = 0.0

        self.speed = 0.0
        self.pos = (0.0, 0.0)
        self.yaw = 0.0

        self.front_dist = float('inf')
        self.tof_left = float('inf')
        self.tof_right = float('inf')

        self.commanded_speed = 0.0
        self.recovery_done = False
        self.parking_done = False
        self.parking_ready = False     # parking_controller: 枠の手前に来た / 引き継ぎ済み

        # ---------------- スタック検出の内部状態 ----------------
        self._not_moving_since = None
        self._pos_hist = deque()          # (t, x, y)
        self._dir_hist = deque()          # (t, sign)
        self._last_dir = 0
        self.stuck = False
        self.stuck_reason = ''

        # ---------------- Publisher ----------------
        self.pub_active = node.create_publisher(String, '/active_controller', 10)
        self.pub_drive = node.create_publisher(DriveCommand, '/drive_cmd', 10)
        self.pub_gate = node.create_publisher(Int8, '/behavior/gate_direction', 10)
        self.pub_state = node.create_publisher(String, '/behavior/state', 10)
        self.pub_lane_swap = node.create_publisher(Int8, '/route/lane_swap', 10)
        self.pub_back_req = node.create_publisher(Float32, '/behavior/recovery_back_m', 10)
        node.create_subscription(Float32MultiArray, '/mppi/follow_state', self._cb_follow, 10)
        self.pub_recovery_started = node.create_publisher(
            Bool, '/behavior/recovery_started', 10)
        self.pub_stuck = node.create_publisher(Bool, '/behavior/stuck', 10)
        self.pub_finish = node.create_publisher(Float32, '/behavior/finish_cooldown', 10)

        # ---------------- Subscriber ----------------
        node.create_subscription(Bool, '/run', self._cb_run, 10)
        node.create_subscription(LaneInfo, '/lane_info', self._cb_lane, 10)
        node.create_subscription(ArrowSign, '/arrow_sign', self._cb_arrow, 10)
        node.create_subscription(SurfaceState, '/surface_state', self._cb_surface, 10)
        node.create_subscription(ZoneState, '/zone_state', self._cb_zone, 10)
        node.create_subscription(RaceStatus, '/race_status', self._cb_race, 10)
        node.create_subscription(ParkingTarget, '/parking_target', self._cb_parking, 10)
        node.create_subscription(VehicleStatus, '/vehicle_status', self._cb_vehicle, 10)
        # 位置と速度は sensor_fusion の推定 (LiDAR で補正した位置、空転を除いた速度)。
        # /odom (推測航法) は空転で速度・距離を多く数え、スタック判定が誤発火した (2026-09-28)
        node.create_subscription(Odometry, '/fusion/odom', self._cb_odom, 20)
        # 衝突検知: 水平加速度が大きいサンプルだけ imu_filter_node が出す (50 Hz の生データは購読しない。CPU 対策)
        node.create_subscription(Float32, '/imu/accel_peak', self._cb_accel_peak, 20)
        # センサ (ToF / 超音波) は実機ドライバに合わせ BEST_EFFORT で購読する
        sensor_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        node.create_subscription(Range, '/sensors/sonar_front', self._cb_front, sensor_qos)
        node.create_subscription(Range, '/sensors/tof_left', self._cb_tof_l, sensor_qos)
        node.create_subscription(Range, '/sensors/tof_right', self._cb_tof_r, sensor_qos)
        # 前後進の入れ替わり: 符号が変わったときだけ cmd_arbiter が出す (50 Hz の /actuator_cmd は購読しない)
        node.create_subscription(Int8, '/arbiter/throttle_sign', self._cb_throttle_sign, 10)
        node.create_subscription(Bool, '/behavior/recovery_done',
                                 self._cb_recovery_done, 10)
        node.create_subscription(Bool, '/behavior/parking_done',
                                 self._cb_parking_done, 10)
        node.create_subscription(Bool, '/behavior/parking_ready',
                                 lambda m: setattr(self, 'parking_ready', bool(m.data)), 10)
        node.create_subscription(Float32, '/arbiter/speed_target',
                                 self._cb_speed_target, 10)
        node.create_subscription(OpponentInfo, '/opponent_info',
                                 self._cb_opponent, 10)
        node.create_subscription(PlanStatus, '/plan/status', self._cb_plan, 10)
        node.create_subscription(Bool, '/mppi/healthy',
                                 self._cb_mppi_health, 10)
        node.create_subscription(FusionState, '/fusion/state', self._cb_fusion, 10)
        # LiDAR の景色が動いていない (= 止められている)。車輪速が嘘をつく実機のための入力。来なければ無効
        self.lidar_stalled = False
        self._lidar_stalled_t = 0.0
        node.create_subscription(Bool, '/fusion/stalled', self._cb_lidar_stalled, 10)
        # LiDAR の景色が動いている。判定B (no_progress) を止める。地図との照合が直線で位置を前後に引き戻すと、
        # 位置の窓だけでは走行中に立つ (✎ 2026-10-29 実機: 0.4 m/s で走っているのに 4 回後退)。来なければ無効
        self.scene_moving = False
        self._scene_moving_t = 0.0
        self._scene_veto_log_t = 0.0
        node.create_subscription(Bool, '/fusion/scene_moving', self._cb_scene_moving, 10)
        node.create_subscription(PlanStatus, '/route/status', self._cb_route, 10)
        node.create_subscription(Bool, '/behavior/turnaround_done',
                                 self._cb_turnaround_done, 10)

        # ツリーが毎ティック書き換える出力。
        # ティック中は値を溜めるだけにして、ティック後に 1 回だけ publish する。
        # こうしないと、リアクティブ Selector が複数の枝を評価する過程で
        # 途中の枝の値が一瞬だけ流れてしまう。
        self.active_controller = ''
        self.gate_direction = 0
        self.finish_request = None       # このティックでゴール後モードを要求した側

    # =================================================================
    # コールバック
    # =================================================================
    def _too_old(self, header):
        """
        メッセージのタイムスタンプで鮮度を見る (受信時刻では見ない)。

        到着が遅れた古い状態でツリーを分岐させると、実際にはもう変わって
        いる状況に対して行動を選んでしまう。stamp が未設定 (0) のものは
        判定できないので通す。
        """
        t = header.stamp.sec + header.stamp.nanosec * 1e-9
        if t <= 0.0:
            return False
        now = self.node.get_clock().now().nanoseconds * 1e-9
        return (now - t) > self.data_timeout
    def _cb_run(self, msg):
        self.run = bool(msg.data)

    def _cb_lane(self, msg):
        if self._too_old(msg.header):
            return
        self.lane = msg
        self.lane_time = time.monotonic()

    def _cb_arrow(self, msg):
        self.arrow = msg

    def _cb_plan(self, msg):
        # 鮮度は stamp 基準。古い計画は受け取らない (= 枝が成立しない)
        if self._too_old(msg.header):
            return
        self.plan = msg
        self.plan_time = time.monotonic()

    def _cb_route(self, msg):
        self.route = msg
        self.route_time = time.monotonic()

    def _cb_turnaround_done(self, msg):
        self.turnaround_done = bool(msg.data)

    def _cb_mppi_health(self, msg):
        was_ok = self.mppi_health
        self.mppi_health = bool(msg.data)
        self.mppi_health_time = time.monotonic()
        if self.mppi_health:
            self._mppi_bad_since = None
        elif self._mppi_bad_since is None:
            # 直前まで健全だったときだけ猶予する (起動直後など一度も健全でないときは待たない)
            self._mppi_bad_since = self.mppi_health_time if was_ok else -1e9

    @property
    def mppi_usable(self):
        """MPPI が使えるか (自己診断 True かつ途絶していない)。"""
        now = time.monotonic()
        fresh = (now - self.mppi_health_time) < self.data_timeout
        brief = (self._mppi_bad_since is not None and self.mppi_health_time > 0.0
                 and now - self._mppi_bad_since < self.mppi_grace)
        return fresh and (self.mppi_health or brief)

    def _cb_lidar_stalled(self, msg):
        self.lidar_stalled = bool(msg.data)
        self._lidar_stalled_t = time.monotonic()

    def _cb_scene_moving(self, msg):
        self.scene_moving = bool(msg.data)
        self._scene_moving_t = time.monotonic()

    def _cb_fusion(self, msg):
        if self._too_old(msg.header):
            return
        self.fusion = msg
        self.fusion_time = time.monotonic()

    def _cb_surface(self, msg):
        self.surface = msg

    def _cb_zone(self, msg):
        self.zone = msg

    def _cb_race(self, msg):
        prev = self.race.phase if self.race is not None else RaceStatus.PHASE_IDLE
        if msg.phase == RaceStatus.PHASE_FINISHED:
            # 走行中からのゴールだけ。駐車チャレンジの後は既に止まっている
            if prev == RaceStatus.PHASE_RACING and self._finished_at is None:
                self._finished_at = time.monotonic()
                self._finish_done = False
        else:
            self._finished_at = None
            self._finish_done = False
        self.race = msg

    def _cb_parking(self, msg):
        self.parking = msg

    def _cb_vehicle(self, msg):
        self.vehicle = msg

    def _cb_front(self, msg):
        self.front_dist = msg.range

    def _cb_tof_l(self, msg):
        self.tof_left = msg.range

    def _cb_tof_r(self, msg):
        self.tof_right = msg.range

    def _cb_throttle_sign(self, msg):
        # 実際に ESC へ出ている指令の符号を前後進の反転検出に使う (cmd_arbiter が ±0.05 で決めた符号)
        sign = int(msg.data)
        now = time.monotonic()
        if sign != 0 and sign != self._last_dir:
            self._dir_hist.append((now, sign))
            self._last_dir = sign

    def _cb_speed_target(self, msg):
        self.commanded_speed = msg.data

    def _cb_opponent(self, msg):
        self.opponent = msg
        self.opponent_time = time.monotonic()

    def _cb_recovery_done(self, msg):
        self.recovery_done = bool(msg.data)

    def _cb_parking_done(self, msg):
        self.parking_done = bool(msg.data)

    def _cb_follow(self, msg):
        d = list(msg.data)
        if len(d) >= 3:
            self.follow = (d[0] > 0.5, d[1], d[2], time.monotonic())

    def _cb_accel_peak(self, msg):
        a = float(msg.data)
        if a > self._imu_peak:
            self._imu_peak = a

    def _cb_odom(self, msg):
        self.speed = msg.twist.twist.linear.x
        self._speed_hist.append((time.monotonic(), abs(self.speed)))
        self.pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pos_hist.append((time.monotonic(), *self.pos))

    # =================================================================
    # 派生状態
    # =================================================================
    @property
    def lane_valid(self):
        if self.lane is None:
            return False
        if time.monotonic() - self.lane_time > self.data_timeout:
            return False
        return bool(self.lane.valid)

    @property
    def plan_valid(self):
        """ローカル経路計画が新しくて使えるか。"""
        if self.plan is None:
            return False
        if time.monotonic() - self.plan_time > self.data_timeout:
            return False
        return bool(self.plan.valid)

    @property
    def plan_blocked(self):
        return (self.plan is not None
                and time.monotonic() - self.plan_time <= self.data_timeout
                and bool(self.plan.blocked))

    @property
    def fusion_fresh(self):
        return (self.fusion is not None
                and time.monotonic() - self.fusion_time <= self.data_timeout)

    @property
    def zone_id(self):
        return self.zone.zone if self.zone is not None else ZoneState.ZONE_UNKNOWN

    @property
    def race_phase(self):
        return self.race.phase if self.race is not None else RaceStatus.PHASE_IDLE

    @property
    def race_mode(self):
        return self.race.mode if self.race is not None else RaceStatus.MODE_IDLE

    @property
    def arrow_direction(self):
        if self.arrow is None:
            return ArrowSign.DIR_UNKNOWN
        return self.arrow.stable_direction

    @property
    def opponent_ahead(self):
        """前方に他車が安定検出されているか (決勝の追い越し判断に使う)。"""
        if self.opponent is None:
            return False
        if time.monotonic() - self.opponent_time > self.data_timeout:
            return False
        return bool(self.opponent.stable_detected)

    @property
    def finish_cooldown(self):
        """ゴール後の減速中か。止まるか時間切れで終わり、以後は False のまま。"""
        if not self.run or self._finished_at is None or self._finish_done:
            return False
        dt = time.monotonic() - self._finished_at
        if dt > self.finish_max_s or (dt > self.finish_min_s
                                      and abs(self.speed) < self.finish_stop_speed):
            self._finish_done = True
            self.log.info(f"ゴール後の減速を終了 ({dt:.1f} s, v={self.speed:.2f} m/s) → 停止")
            return False
        return True

    @property
    def is_final(self):
        return self.race_mode == RaceStatus.MODE_FINAL

    # =================================================================
    # スタック検出
    # =================================================================
    def update_stuck(self):
        now = time.monotonic()

        # 古い履歴を捨てる
        while self._pos_hist and now - self._pos_hist[0][0] > self.pos_window:
            self._pos_hist.popleft()
        while self._dir_hist and now - self._dir_hist[0][0] > self.osc_window:
            self._dir_hist.popleft()
        while self._speed_hist and now - self._speed_hist[0][0] > 0.5:
            self._speed_hist.popleft()

        wants_to_move = abs(self.commanded_speed) > self.stuck_cmd_th
        moving = abs(self.speed) > self.stuck_speed_th
        if self.lidar_stalled and now - self._lidar_stalled_t < 1.0:
            moving = False                # 車輪は回っていると言うが景色が動いていない

        # 前方に他車がいて意図的に低速追走している間は、スタック発火を遅らせる。
        # 前車が一時的に詰まっているだけの状況で毎回脱出に入ると、
        # かえって順位を落とすため。ただし長く動けなければ最終的には発火し、
        # 後退して回り込む (脱出＝実質的な追い越し) に委ねる。
        grace = self.opponent_stuck_grace if self.opponent_ahead else 0.0

        # --- 発進したか (判定A〜Dに共通の前提) ---
        # スタート直後の静止は正常なのに、速度は tau≈0.35s で立ち上がるので
        # 「指令あり・実速度ゼロ」の窓が必ずできる。ここを抑えないと判定A/Bが
        # 空振りで発火し、開始 9 秒のあいだに脱出と通常走行が入れ替わり続けて
        # 救済 8 回 = +40 秒のペナルティになる (実測)。判定Dだけ抑えても、
        # A/B/C が素通しなら同じことが起きる。
        # 一度でも動けば以降は通常どおり。動かないまま猶予が切れた場合は
        # 本当にスタートラインで嵌まっているので、そこからは発火してよい。
        # 駐車のフェーズでも、駐車を引き継ぐまでは普段どおり走っているので判定を効かせる (✎ 2026-09-28:
        # ⑤で止まった車の後ろで待っている間に駐車のフェーズに入ると、入り直しもスタック判定も止まって
        # 待ち続け、枠へ向かえなかった)。引き継いだ後は駐車の枝が脱出より上なので関係しない
        racing = (self.run and self.race is not None
                  and (self.race.phase == RaceStatus.PHASE_RACING
                       or (self.race.phase == RaceStatus.PHASE_PARKING and not self.parking_ready)))
        if not racing:
            self._racing_since = None
            self._ever_moved = False
            self._started_prev = False       # 次の発進でもう一度捨てさせる
        elif self._racing_since is None:
            self._racing_since = now
        if moving:
            self._ever_moved = True
        started = self._ever_moved or (
            self._racing_since is not None
            and now - self._racing_since > self.deadlock_start_grace)
        # 発進した瞬間に、それ以前の静止していた履歴を捨てる。
        # 残すと判定B が「1.6秒窓の移動量」を発進前の位置と比べてしまい、
        # 全力で加速している最中に no_progress で発火する
        # (実測: 発進 0.16 秒後、v=0.47m/s まで上がっている時点で発火)。
        # 判定C の前後進履歴も同じ理由で捨てる。
        if started and not self._started_prev:
            self._pos_hist.clear()
            self._dir_hist.clear()
            self._last_dir = 0
        self._started_prev = started
        # 脱出の後、前へ動き出すまでの位置 (惰性の後退を含む) は判定B の窓に入れない (パラメータ post_recovery_forward_wait_s の説明)
        if now < self._await_fwd_until:
            if self.speed > self.stuck_speed_th:
                self._await_fwd_until = 0.0
            else:
                self._pos_hist.clear()

        # --- 逆向きの切り返し (パラメータ wrong_way_time_s の説明) ---
        # 切り返し中は前後進をくり返すので、スタック判定 (特に判定C) は止める
        if self._update_turnaround(now, racing, started):
            self._pub_bool(self.pub_stuck, False)
            return

        # --- 脱出中は判定を作り直さずに保持する (パラメータ stuck_latch_max_s の説明) ---
        if self.stuck:
            if not racing:
                self.log.info("走行停止のため脱出を中断")
                self.clear_stuck()
            elif now - self._stuck_since > self._latch_cur:
                self.log.error(
                    f"脱出が {self._latch_cur:.1f} s で完了しない。通常走行へ戻す")
                self.clear_stuck()
            else:
                self._imu_peak = 0.0     # 脱出中の衝撃で、完了直後に再発火させない
                self._pub_bool(self.pub_stuck, True)
                return

        # --- 判定A:動けと指令しているのに車輪が回っていない ---
        if wants_to_move and not moving:
            if self._not_moving_since is None:
                self._not_moving_since = now
        else:
            self._not_moving_since = None

        stuck_a = (started and self._not_moving_since is not None
                   and now - self._not_moving_since > self.stuck_time + grace)

        # --- 判定B: 車輪は回っているのに位置が進んでいない (空転/壁押し) ---
        stuck_b = False
        if started and wants_to_move and len(self._pos_hist) >= 2:
            t0, x0, y0 = self._pos_hist[0]
            if now - t0 >= (self.pos_window + grace) * 0.9:
                d = math.hypot(self.pos[0] - x0, self.pos[1] - y0)
                stuck_b = d < self.pos_delta
                if stuck_b and self.scene_moving and now - self._scene_moving_t < 1.0:
                    stuck_b = False
                    if now - self._scene_veto_log_t > 2.0:
                        self._scene_veto_log_t = now
                        self.log.info(f"位置は {d:.2f} m しか進んでいないが LiDAR の景色は動いている → no_progress にしない")

        # --- 判定C: 前後進の繰り返し (レギュレーションのスタック定義そのもの) ---
        stuck_c = started and len(self._dir_hist) >= self.osc_count

        # --- 判定D: 走行中なのに止まったまま (指令に関係なく) ---
        # cmd_arbiter は前方が近いと速度上限を 0 まで絞る。壁に鼻先を
        # 付けてしまうと「指令 0・実速度 0」で判定A〜Cが全て空振りし、
        # 永久に止まったままになる (実測で確認)。ここで拾って脱出へ回す。
        if racing and started and not moving:
            if self._deadlock_since is None:
                self._deadlock_since = now
        else:
            self._deadlock_since = None
        stuck_d = (self._deadlock_since is not None
                   and now - self._deadlock_since > self.deadlock_time + grace)

        # 実際に前進できているか (位置窓内の正味移動量)。十分進んでいれば、
        # スロットル符号の揺れによる見かけの振動は誤検出なので発火させない。
        progressing = False
        if len(self._pos_hist) >= 2:
            t0, x0, y0 = self._pos_hist[0]
            if now - t0 >= self.pos_window * 0.5:
                net = math.hypot(self.pos[0] - x0, self.pos[1] - y0)
                progressing = net > self.progress_delta

        # --- 判定E: IMU の衝撃 (壁への衝突)。速度が落ちる前に拾って直ちに後退へ ---
        # 「進んでいる」ことは衝突の否定にならない (当たる直前まで進んでいる) ので、
        # progressing では抑えない。脱出中とその直後 (cooldown) は見ない。
        peak, self._imu_peak = self._imu_peak, 0.0
        if racing:
            self._imu_peak_all = max(self._imu_peak_all, peak)
        else:
            self._imu_peak_all = 0.0
        stuck_e = False
        if (self.collision_th > 0.0 and racing and started and not self.stuck
                and now >= self._collision_ready_t and peak > self.collision_th):
            v_recent = max((v for _, v in self._speed_hist), default=abs(self.speed))
            if v_recent >= self.collision_min_speed:
                stuck_e = True
                self.collision_accel = peak

        # --- 他の車の後ろで待っている (MPPI が後ろにつく) 間は A〜D を止める ---
        if (self.follow is not None and self.follow[0]
                and now - self.follow[3] < self.follow_timeout):
            self._follow_last_t = now
        following = now - self._follow_last_t < self.follow_hold
        if following:
            if self._follow_since is None:
                self._follow_since = now
        else:
            self._follow_since = None
        if following and now - self._follow_since < self.follow_suppress_max:
            stuck_a = stuck_b = stuck_c = stuck_d = False
        # --- ⑤狭い道で前の車が止まったまま動かない → 下がって、もう一方の車線へ入り直す ---
        stuck_n = False
        x0, y0, x1, y1 = self.narrow_box
        in_narrow = x0 <= self.pos[0] <= x1 and y0 <= self.pos[1] <= y1
        # 前の車の推定速度は使わない (止まっている車でも 0.2〜0.7 m/s にちらつく)。前の車が動いていれば
        # 自分もついて動くので、後ろについたまま自分が止まり続けること自体が「前の車が動かない」の印
        if racing and started and following and in_narrow and not moving:
            if self._nblock_since is None:
                self._nblock_since = now
            elif now - self._nblock_since > self.narrow_wait:
                stuck_n = True
        else:
            self._nblock_since = None

        new_stuck = (((stuck_a or stuck_b or stuck_c) and not progressing)
                     or stuck_d or stuck_e or stuck_n)
        if new_stuck and not self.stuck:
            self._latch_cur = self.stuck_latch_max
            if stuck_n and not stuck_e:
                lane = +1 if self.pos[1] > self.narrow_div_y else -1     # 今の車線の反対側
                back = max(0.4, min(self.narrow_back_max, self.narrow_reentry_x - self.pos[0]))
                self._pub_int8(self.pub_lane_swap, lane)
                self.pub_back_req.publish(Float32(data=float(back)))
                self._latch_cur = self.narrow_latch
                self._nblock_since = None
                self.log.warn(
                    f"狭い道で前の車が {self.narrow_wait:.0f} s 動かない @({self.pos[0]:.2f},{self.pos[1]:.2f}): "
                    f"{back:.2f} m 下がって{'左' if lane > 0 else '右'}の車線へ入り直す")
            self.stuck_reason = (
                'collision' if stuck_e else
                'narrow_blocked' if stuck_n else
                'no_wheel_motion' if stuck_a else
                'no_progress' if stuck_b else
                'oscillation' if stuck_c else 'deadlock'
            )
            if stuck_e:
                self.log.warn(f"衝突検出 (IMU |a|={peak:.1f} m/s^2, v={self.speed:.2f}): 後退へ")
            else:
                self.log.warn(f"スタック検出: {self.stuck_reason}")
            self._pub_bool(self.pub_recovery_started, True)
            self._stuck_since = now
        self.stuck = new_stuck
        self._pub_bool(self.pub_stuck, self.stuck)

    def _update_turnaround(self, now, racing, started):
        """切り返しに入る・保持する・解く。切り返し中なら True。"""
        if self.turnaround:
            if not racing:
                self.clear_turnaround()
            elif now - self._turn_since > self.turnaround_max:
                self.log.error("切り返しが終わらない。通常走行へ戻す")
                self.clear_turnaround()
            else:
                return True
            return False
        fresh = (self.route is not None
                 and now - self.route_time <= self.data_timeout)
        wrong = (racing and started and not self.stuck and fresh
                 and bool(self.route.valid) and bool(self.route.blocked)
                 and self.route.clearance_m <= self.wrong_way_max_offset)
        if not wrong:
            self._wrong_since = None
            return False
        if self._wrong_since is None:
            self._wrong_since = now
        if (now - self._wrong_since >= self.wrong_way_time
                and now >= self._turn_ready_t):
            self.log.warn(f"逆向き ({now - self._wrong_since:.1f} s): 切り返しへ")
            self.turnaround = True
            self.turnaround_done = False
            self._turn_since = now
            self._pub_bool(self.pub_recovery_started, True)
            return True
        return False

    def clear_turnaround(self):
        self.turnaround = False
        self.turnaround_done = False
        self._wrong_since = None
        self._turn_ready_t = time.monotonic() + self.turnaround_cooldown
        # 切り返しの前後進を、直後のスタック判定 (判定C・B) に持ち越さない
        self._not_moving_since = None
        self._deadlock_since = None
        self._pos_hist.clear()
        self._dir_hist.clear()
        self._last_dir = 0

    def clear_stuck(self):
        self.stuck = False
        self._collision_ready_t = time.monotonic() + self.collision_cooldown
        self._imu_peak = 0.0
        self._not_moving_since = None
        self._deadlock_since = None
        self._pos_hist.clear()
        self._dir_hist.clear()
        self._last_dir = 0
        self.recovery_done = False
        self._await_fwd_until = time.monotonic() + self.post_recovery_fwd_wait

    # =================================================================
    # アクション
    # =================================================================
    def begin_tick(self):
        """ティック開始時に出力をリセットし、経路計画の採否を更新する。"""
        self.active_controller = ''
        self.gate_direction = 0
        self.finish_request = None
        self._update_plan_gate()

    def _update_plan_gate(self):
        """経路計画を使ってよいか (ヒステリシス付き) を 1 ティックに 1 回決める。"""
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
        """ティック終了時に、確定した出力を publish する。"""
        m = String()
        m.data = self.active_controller
        self.pub_active.publish(m)

        g = Int8()
        g.data = int(self.gate_direction)
        self.pub_gate.publish(g)

        # ゴール後モードは要求があるティックだけ出す (途絶で MPPI は通常に戻る)
        if self.finish_request is not None:
            f = Float32()
            f.data = float(self.finish_request)
            self.pub_finish.publish(f)

    def set_controller(self, name):
        self.active_controller = name

    def set_gate_direction(self, direction):
        """+1: 左へ寄せる / -1: 右へ寄せる / 0: なし"""
        self.gate_direction = int(direction)

    def set_finish_cooldown(self, side):
        """ゴール後モードを MPPI に要求する。+1 左 / -1 右 / 0 自動。"""
        self.finish_request = int(side)

    def publish_drive(self, cmd: DriveCommand):
        cmd.header.stamp = self.node.get_clock().now().to_msg()
        cmd.source = 'behavior'
        self.pub_drive.publish(cmd)

    def publish_state(self, text):
        m = String()
        m.data = text
        self.pub_state.publish(m)

    @staticmethod
    def _pub_int8(pub, value):
        m = Int8()
        m.data = int(value)
        pub.publish(m)

    @staticmethod
    def _pub_bool(pub, value):
        m = Bool()
        m.data = bool(value)
        pub.publish(m)
