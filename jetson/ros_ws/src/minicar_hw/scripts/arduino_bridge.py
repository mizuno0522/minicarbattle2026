#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Arduino Nano V3 (ATmega328P) との USB シリアルブリッジ。

Jetson → Arduino : ステアリング / スロットル PWM, アーム, ハートビート
Arduino → Jetson : VL53L0X x4, HC-SR04 x2, 後輪の帯のパルス, ステータス

Arduino に載るのは測距 (ToF x4 / 超音波 x2) と、後輪の白い帯を数える赤外線センサ (D11) だけ。
IMU (MPU-9250) とカメラ (IMX219 魚眼) は Jetson に直結しており本ノードは扱わない。

ファームウェア: arduino/minicar_fw_2026/minicar_fw_2026.ino (プロトコル v3.1)
フレーム形式   : STX | CH | HIGH | LOW | CHK | ETX (6 バイト固定)
"""

import math
import termios
import time

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from minicar_common import live_params
from minicar_common.rear_wheel_tracker import RearWheelTracker, WheelStopGuard
from minicar_common.wheel_speed_model import ThrottleSpeedModel
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

import serial

from sensor_msgs.msg import Range
from std_msgs.msg import Float32, Bool, UInt32
from minicar_msgs.msg import DriveCommand, VehicleStatus


# --- プロトコル定数 (ファームウェアと一致させること) ---
# 対応する FW: minicar_fw_2026.ino の FW_VERSION。
# 古い FW (v3.0) は廃止した 0x19/0x1A も流してくるが、こちらは無視するので
# 「後方45度 ToF が届かない」ではなく**バージョン不一致として警告**する。
# v3.7 から舵の中立・左右の端をこのノードが Nano へ送る (Nano は EEPROM に保存し、起動時とフェイルセーフでその中立を出す)
# v3.8: 後輪センサの短い点滅を除く・ブレーキだけの指令 (v3.7 は見積もり rpm_model:=true のときだけ走れる)
FW_VERSION_EXPECTED = 0x0380
FW_VERSION_COMPATIBLE = (0x0370, 0x0380)
FW_VERSION_REAR_WHEEL = 0x0380   # 後輪センサで走るのに要る版
RPM_LINK_TIMEOUT_S = 0.3         # 本数 (0x14、50 ms ごと) がこれだけ来なければ通信の故障
YAW_RATE_TIMEOUT_S = 0.2

STX = 0x02
ETX = 0x03

CMD_STEER = 0x01
CMD_THROTTLE = 0x02
CMD_ARM = 0x03
CMD_HEARTBEAT = 0x04
CMD_PING = 0x05
CMD_STEER_CENTER = 0x06   # v3.7
CMD_STEER_MIN = 0x07
CMD_STEER_MAX = 0x08
CMD_BRAKE_ONLY = 0x09     # v3.8: 1 = 負のスロットルを後退へ移らせず、ブレーキだけにする

CH_TOF_LEFT = 0x11
CH_TOF_RIGHT = 0x12
CH_SONAR = 0x13
CH_RPM = 0x14
CH_STATUS = 0x15
CH_VERSION = 0x16
# ToF x4 / 超音波 x2 (v3.1)
CH_TOF_FL = 0x17          # 左前45度
CH_TOF_FR = 0x18          # 右前45度
# 0x19 / 0x1A は後方45度 ToF に割り当てていたが v3.1 で廃止 (欠番)
CH_SONAR_REAR = 0x1B      # 後方超音波
CH_STEER_CENTER = 0x1C    # v3.7: Nano が持っている舵の設定 (us)
CH_STEER_MIN = 0x1D
CH_STEER_MAX = 0x1E

ST_ARMED = 1 << 0
ST_FAILSAFE = 1 << 1
ST_TOF_L_OK = 1 << 2
ST_TOF_R_OK = 1 << 3
ST_SONAR_OK = 1 << 4
ST_RPM_OK = 1 << 5
ST_REVERSING = 1 << 6
ST_TOF_FL_OK = 1 << 7
ST_TOF_FR_OK = 1 << 8
# bit9 / bit10 は後方45度 ToF 用だったが v3.1 で欠番
ST_SONAR_R_OK = 1 << 11

INVALID = 0xFFFF

# 115200bps で実時間に届くのは最大 1152 バイト/0.1 秒 (実際は約 90 バイト)。
# これを超えて届くのはポートを開く前から溜まっていた古いデータなので捨てる。
BACKLOG_BYTES_PER_WINDOW = 2000
BACKLOG_WINDOW_S = 0.1


class ArduinoBridge(Node):

    def __init__(self):
        super().__init__('arduino_bridge')

        # ---------------- パラメータ ----------------
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)

        # PWM 較正値。サーボ/ESC 個体差があるため必ず実車で調整すること。
        self.declare_parameter('steer_center_us', 1500)
        self.declare_parameter('steer_left_us', 1900)    # steer_norm = +1.0
        self.declare_parameter('steer_right_us', 1100)   # steer_norm = -1.0
        # 舵指令の上限 (リミッター)。換算 (us/steer_norm) は変えず、出す範囲だけを切る。
        # サーボの端まで切るとリンクが噛み込む車体では、噛み込む手前の値にする
        self.declare_parameter('steer_limit_norm', 1.0)
        self.declare_parameter('throttle_neutral_us', 1500)
        self.declare_parameter('throttle_max_us', 1900)  # throttle_norm = +1.0
        self.declare_parameter('throttle_min_us', 1100)  # throttle_norm = -1.0

        # ドライブトレイン (M-05 前輪駆動). ★実測較正必須★
        #   docs/calibration.md の「車輪速較正」手順で求めること。
        self.declare_parameter('tire_diameter_m', 0.063)
        self.declare_parameter('gear_ratio_total', 8.27)      # 内部2.6 x スパー70/ピニオン22
        self.declare_parameter('pulses_per_motor_rev', 2.0)

        # ToF / 超音波の取付位置 (base_link 基準)
        self.declare_parameter('tof_side_offset_m', 0.09)
        self.declare_parameter('sonar_forward_offset_m', 0.15)

        self.declare_parameter('cmd_timeout_s', 0.25)
        # RPM センサが信用できないとき (2026-10-10: 中立でも毎秒 9〜16 パルスの誤パルス) の縮退。
        # true ならパルスを捨て、出しているスロットルから車輪速を見積もって同じトピックへ出す。
        # 測って合わせる制御が効かなくなるので、スロットルに低い上限も掛ける。
        self.declare_parameter('rpm_model', False)
        self.declare_parameter('rpm_model_max_throttle', 0.16)
        # 前進の見積もり v = gain * (thr - offset)、上限 v_max。既定は 2026-10-10 の床の実測 (スロットル 0.10〜0.12 だけ)。
        # tools/calib/throttle_speed_lidar.py で高いスロットルまで測ったら、ここと rpm_model_max_throttle を合わせて上げる
        self.declare_parameter('rpm_model_fwd_gain', 10.0)
        self.declare_parameter('rpm_model_fwd_offset', 0.075)
        self.declare_parameter('rpm_model_v_max', 1.2)
        # 見積もりの減速の上限 [m/s^2]。スロットルを抜いても実車はすぐには止まらない。一次遅れ 0.3 秒のまま落とすと
        # 見積もりだけ先に遅くなり、速度制御がブレーキをやめて実車が速いまま角に入る (2026-10-11 の録画: 1.3 m/s から
        # ほぼ中立で止まるまで約 2 秒 = 0.65〜0.9、惰行の実測 0.38)。ブレーキ (負のスロットル) の値は未実測の控えめな仮置き
        self.declare_parameter('rpm_model_coast_decel', 0.6)
        self.declare_parameter('rpm_model_brake_decel', 2.0)
        # ブレーキ中の減速度をブレーキの強さに比例させる: coast + gain × |スロットル| (上限 brake_max)。0 なら従来どおり一定値。
        # 2026-10-12 実機: ニュートラルブレーキ MAX (-1.0) で実際は 2.6〜4.0 m/s2 で減速するのに見積もりは 2.0 一定で、
        # 角の進入のたびに見積もりの速度が実際より高く残り、位置の推定が先へ流れて壁際で頭打ち → 再位置決めの飛び
        self.declare_parameter('rpm_model_brake_gain', 0.0)
        self.declare_parameter('rpm_model_brake_max', 4.5)
        # 前進のあとの後退は FW (v3.6、回転センサなし) がブレーキ 1.2 秒 + 中立 0.1 秒を挟む。その間は見積もりを後ろへ進めない
        # (0 = 従来どおりすぐ後退とみなす)。無いと、復帰の後退が実際に動き出す前から「下がった」と数えられる (2026-10-13 sim)
        self.declare_parameter('rpm_model_reverse_wait_s', 0.0)
        # 見積もりの式 (minicar_common/wheel_speed_model.py)。lag = 上の一次遅れ (2026-10-10〜)、
        # esc = 2026-10-12 の録画から取り出した車の式 (時定数 0.83 s・加速の上限 2.8・惰行 0.6 + 0.2 v・ブレーキ 1.5 × |スロットル|・
        # 大きく切ったときの抵抗)。lag は実車より約 15% 速く出ていた (3 周の距離 133 m、LiDAR から出した値は 114.5 m)。
        # esc の値は wheel_speed_model.ESC_DEFAULTS、前進の切片だけ rpm_model_fwd_offset を使う
        self.declare_parameter('rpm_model_kind', 'lag')
        # ✎ 2026-11-07: esc の式の傾き (0 = wheel_speed_model.ESC_DEFAULTS の 10.5)。sim の車 (11/4 に 10/29 の録画 13 本へ
        #   合わせた 12.0×(thr−0.045)・τ0.83・加速 2.8) と同じ式で見積もるとき 12.0
        self.declare_parameter('rpm_model_esc_gain', 0.0)
        # 後輪の帯を数えるセンサ (rpm_model が false のとき。minicar_common/rear_wheel_tracker.py)。
        # センサを付けた後輪の横位置 [m]。左が正。車体の中心の距離へ直すのに使う (0 = 直さない)
        self.declare_parameter('wheel_lateral_offset_m', 0.0)
        self.declare_parameter('publish_rate_hz', 100.0)
        # 使わない距離センサ (frame 名の頭、例 ['tof', 'sonar_front'])。不安定なセンサを外したのと同じにする
        # (出さない)。sim の 3 台戦で前の超音波と ToF は外してよく、後ろの超音波は駐車に要る (✎ 2026-10-07、
        # docs/final3_logic_tree.md 26.)
        self.declare_parameter('ranges_off', [''])

        p = self.get_parameter
        self.ranges_off = tuple(x for x in (p('ranges_off').value or []) if x)
        if self.ranges_off:
            self.get_logger().warn(f"距離センサを使わない: {', '.join(self.ranges_off)}")
        self.port = p('port').value
        self.baud = p('baudrate').value

        self.steer_center = int(p('steer_center_us').value)
        self.steer_left = int(p('steer_left_us').value)
        self.steer_right = int(p('steer_right_us').value)
        self.steer_limit = max(0.0, min(1.0, float(p('steer_limit_norm').value)))
        if self.steer_limit < 1.0:
            self.get_logger().warn(f'舵指令を ±{self.steer_limit:.2f} で切ります')
        self.thr_neutral = int(p('throttle_neutral_us').value)
        self.thr_max = int(p('throttle_max_us').value)
        self.thr_min = int(p('throttle_min_us').value)

        self.tire_circ_m = math.pi * float(p('tire_diameter_m').value)
        self.gear_ratio = float(p('gear_ratio_total').value)
        self.ppr = float(p('pulses_per_motor_rev').value)
        self.rpm_model = bool(p('rpm_model').value)
        self.rpm_model_max_thr = float(p('rpm_model_max_throttle').value)
        self.rpm_model_gain = float(p('rpm_model_fwd_gain').value)
        self.rpm_model_offset = float(p('rpm_model_fwd_offset').value)
        self.rpm_model_v_max = float(p('rpm_model_v_max').value)
        self.rpm_model_coast_decel = float(p('rpm_model_coast_decel').value)
        self.rpm_model_brake_decel = float(p('rpm_model_brake_decel').value)
        self.rpm_model_brake_gain = float(p('rpm_model_brake_gain').value)
        self.rpm_model_brake_max = float(p('rpm_model_brake_max').value)
        self.rpm_model_rev_wait = float(p('rpm_model_reverse_wait_s').value)
        self.rpm_model_kind = str(p('rpm_model_kind').value)
        self._model = ThrottleSpeedModel(
            kind=self.rpm_model_kind, gain=self.rpm_model_gain, offset=self.rpm_model_offset, v_max=self.rpm_model_v_max,
            coast_decel=self.rpm_model_coast_decel, brake_decel=self.rpm_model_brake_decel,
            brake_gain=self.rpm_model_brake_gain, brake_max=self.rpm_model_brake_max,
            reverse_wait_s=self.rpm_model_rev_wait,
            esc=({'gain': float(p('rpm_model_esc_gain').value)} if float(p('rpm_model_esc_gain').value) > 0.0 else None))
        self.rear = RearWheelTracker(self.tire_circ_m / (self.ppr * self.gear_ratio),
                                     lateral_offset_m=float(p('wheel_lateral_offset_m').value))
        self._rpm_lost = False        # 本数の通信 (0x14) が途絶えている
        self._t_start = time.monotonic()
        self._pulse_total = 0
        self._yaw_rate, self._yaw_rate_t = 0.0, 0.0
        self.guard = WheelStopGuard()
        self._guard_out = None        # アクセルを切っているとき (スロットル, ブレーキだけにするか)
        self._cmd_thr_norm = 0.0
        self._brake_only = False
        self._cmd_steer_norm = 0.0
        # 走行中に変えられる値 (tune.py)。スロットル上限と見積もりの上限は組で上げる
        live_params.attach(self, {
            'rpm_model_max_throttle': lambda v: setattr(self, 'rpm_model_max_thr', v),
            'rpm_model_v_max': lambda v: setattr(self._model, 'v_max', v),
            'steer_limit_norm': lambda v: setattr(self, 'steer_limit', max(0.0, min(1.0, v))),
            'rpm_model_brake_gain': lambda v: setattr(self._model, 'brake_gain', max(0.0, v)),
            'rpm_model_brake_max': lambda v: setattr(self._model, 'brake_max', max(0.5, v))})
        if self.rpm_model:
            self.get_logger().warn('RPM を使わず、スロットルから車輪速を見積もります '
                                   f'(スロットル上限 {self.rpm_model_max_thr:.2f}、式 {self.rpm_model_kind}、esc 傾き {self._model.esc["gain"]:.1f})')

        else:
            self.get_logger().info(f'後輪の帯を数えます: 1 本 {self.rear.d * 1000:.1f} mm、横位置 {self.rear.y_w:+.3f} m、'
                                   f'スロットル上限 {self.rpm_model_max_thr:.2f}、速さは直近 {self.rear.window_s:.1f} 秒の本数')

        self.tof_offset = float(p('tof_side_offset_m').value)
        self.sonar_offset = float(p('sonar_forward_offset_m').value)

        self.cmd_timeout_s = float(p('cmd_timeout_s').value)
        rate = float(p('publish_rate_hz').value)

        # ---------------- シリアル ----------------
        self.ser = None
        self._open_serial()

        # ---------------- 状態 ----------------
        self.rx_buf = bytearray()
        self.last_cmd_time = 0.0
        self.armed = False
        self.status_bits = 0
        self.fw_version = 0
        self.fw_steer = {}            # Nano から返ってきた舵の設定 (CH_STEER_*)
        self.frame_errors = 0
        self.checksum_errors = 0
        self._rx_count = 0
        self._rx_window_start = time.monotonic()
        self.link_hz = 0.0

        self.wheel_speed_mps = 0.0
        self.last_rpm_time = None

        self.cur_steer_us = self.steer_center
        self.cur_thr_us = self.thr_neutral

        # ---------------- QoS ----------------
        # センサはベストエフォート、遅延より鮮度を優先
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ---------------- Publisher ----------------
        self.pub_tof_l = self.create_publisher(Range, '/sensors/tof_left', sensor_qos)
        self.pub_tof_r = self.create_publisher(Range, '/sensors/tof_right', sensor_qos)
        self.pub_sonar = self.create_publisher(Range, '/sensors/sonar_front', sensor_qos)
        # 前方 45 度 ToF (斜め)
        self.pub_tof_fl = self.create_publisher(Range, '/sensors/tof_fl', sensor_qos)
        self.pub_tof_fr = self.create_publisher(Range, '/sensors/tof_fr', sensor_qos)
        # 後方は超音波 1 本だけ。前方マウントの LiDAR は後ろが死角なので、
        # 後退時に見えるのはこのセンサだけになる (後方45度 ToF は廃止)。
        self.pub_sonar_rear = self.create_publisher(
            Range, '/sensors/sonar_rear', sensor_qos)
        self.pub_wheel = self.create_publisher(Float32, '/sensors/wheel_distance', 10)
        # 数えた本数の合計 (加工なし)。帯の読み取りの確認と 5 m の較正に使う
        self.pub_pulses = self.create_publisher(UInt32, '/sensors/wheel_pulses', 10)
        self.pub_status = self.create_publisher(VehicleStatus, '/vehicle_status', 10)

        # ---------------- Subscriber ----------------
        self.create_subscription(DriveCommand, '/actuator_cmd', self.cb_actuator, 10)
        self.create_subscription(Bool, '/arm', self.cb_arm, 10)
        if not self.rpm_model and self.rear.y_w:
            self.create_subscription(Float32, '/imu/yaw_rate', self.cb_yaw_rate, 1)

        # ---------------- タイマー ----------------
        self.create_timer(1.0 / rate, self.spin_serial)
        self.create_timer(0.1, self.tick_heartbeat)     # 10Hz ハートビート
        self.create_timer(0.2, self.publish_status)

        self.send_frame(CMD_PING, 0)
        self.get_logger().info(
            f"ArduinoBridge started on {self.port} @ {self.baud}"
        )

    # =================================================================
    # シリアル
    # =================================================================
    def _open_serial(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
            self._keep_dtr_on_close()
            time.sleep(0.2)
            self.ser.reset_input_buffer()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"シリアルポートを開けません ({self.port}): {e}")
            self.ser = None
        self._open_time = time.monotonic()
        self._first_frame_seen = False
        self._win_start = self._open_time
        self._win_bytes = 0
        self._backlog_dropped = 0

    def _keep_dtr_on_close(self):
        """閉じても DTR を落とさない (HUPCL を外す)。

        Nano (FTDI) は DTR の立ち下がりでリセットされる。既定ではポートを閉じると
        DTR が落ち、次に開いた瞬間に Nano が再起動して PWM が 1〜2 秒途切れる
        (サーボが脱力し、ESC は無信号の警告音を出す。測距も ToF の初期化が
        終わるまで約 3 秒止まる)。HUPCL を外しておけば 2 回目以降は再起動しない。
        USB を挿し直した後・Jetson 起動後の最初の 1 回だけは避けられない。
        """
        try:
            attrs = termios.tcgetattr(self.ser.fd)
            attrs[2] &= ~termios.HUPCL
            termios.tcsetattr(self.ser.fd, termios.TCSANOW, attrs)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"HUPCL を外せません (次回起動時に Nano が再起動する): {e}")

    def send_frame(self, cmd, value):
        if self.ser is None:
            return
        value = int(value) & 0xFFFF
        hi = (value >> 8) & 0xFF
        lo = value & 0xFF
        chk = STX ^ cmd ^ hi ^ lo
        try:
            self.ser.write(bytes([STX, cmd, hi, lo, chk, ETX]))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"シリアル書き込み失敗: {e}")

    def spin_serial(self):
        if self.ser is None:
            self._open_serial()
            return

        try:
            n = self.ser.in_waiting
            data = self.ser.read(n) if n else b''
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"シリアル読み込み失敗: {e}")
            self.ser = None
            return

        if data and not self._drop_backlog(len(data)):
            self.rx_buf.extend(data)

        # 指令タイムアウト → 中立を送り続ける (フェイルセーフの二重化)
        now = time.monotonic()
        if now - self.last_cmd_time > self.cmd_timeout_s:
            self._write_pwm(self.steer_center, self.thr_neutral)

        self._parse_buffer()
        self._check_rpm_link(now)

    def _check_rpm_link(self, now):
        """本数の通信が途絶えたらアクセルを切る。「0 本」(止まっている) とは別の故障で、また届けば戻る"""
        if self.rpm_model:
            return
        lost = now - (self.last_rpm_time or self._t_start) > RPM_LINK_TIMEOUT_S
        if lost == self._rpm_lost:
            return
        self._rpm_lost = lost
        if lost:
            self.get_logger().error(f'Nano から車輪の本数が {RPM_LINK_TIMEOUT_S} 秒届きません (通信の故障)。アクセルを切ります')
            self._set_brake_only(False)
            self._write_pwm(self.cur_steer_us, self.thr_neutral)
        else:
            self.get_logger().info('Nano からの車輪の本数が届きました')

    def _drop_backlog(self, n):
        """実時間より速く届いたデータ (溜まっていた古いデータ) なら True。

        古い測距値を今の値として配信したり、古い RPM パルスを走行距離に
        足したりしないため、流量が実時間並みに落ちるまで捨てる。
        """
        now = time.monotonic()
        if now - self._win_start >= BACKLOG_WINDOW_S:
            self._win_start = now
            self._win_bytes = 0
        self._win_bytes += n
        if self._win_bytes <= BACKLOG_BYTES_PER_WINDOW:
            if self._backlog_dropped:
                self.get_logger().warn(
                    f"ポートに溜まっていた古いデータ約 {self._backlog_dropped} バイトを捨てた")
                self._backlog_dropped = 0
            return False
        self._backlog_dropped += n + len(self.rx_buf)
        self.rx_buf.clear()
        return True

    def _parse_buffer(self):
        buf = self.rx_buf
        while len(buf) >= 6:
            if buf[0] != STX:
                del buf[0]
                self.frame_errors += 1
                continue

            frame = buf[:6]
            if frame[5] != ETX:
                del buf[0]
                self.frame_errors += 1
                continue

            _, ch, hi, lo, chk, _ = frame
            if chk != (STX ^ ch ^ hi ^ lo):
                del buf[0]
                self.checksum_errors += 1
                continue

            del buf[:6]
            self._rx_count += 1
            if not self._first_frame_seen:
                self._first_frame_seen = True
                dt = time.monotonic() - self._open_time
                if dt > 1.0:
                    self.get_logger().warn(
                        f"Arduino の最初のフレームまで {dt:.1f} 秒 "
                        f"(ポートを開いたときに Nano が再起動した。次回からは起きない)")
                else:
                    self.get_logger().info(f"Arduino から受信開始 ({dt:.2f} 秒)")
            self._handle_frame(ch, (hi << 8) | lo)

        # リンクレート計測
        now = time.monotonic()
        dt = now - self._rx_window_start
        if dt >= 1.0:
            self.link_hz = self._rx_count / dt
            self._rx_count = 0
            self._rx_window_start = now

    def _handle_frame(self, ch, value):
        if ch == CH_TOF_LEFT:
            self._publish_range(self.pub_tof_l, 'tof_left', value,
                                min_r=0.04, max_r=1.30, fov=0.44)
        elif ch == CH_TOF_RIGHT:
            self._publish_range(self.pub_tof_r, 'tof_right', value,
                                min_r=0.04, max_r=1.30, fov=0.44)
        elif ch == CH_SONAR:
            self._publish_range(self.pub_sonar, 'sonar_front', value,
                                min_r=0.02, max_r=4.00, fov=0.26,
                                rtype=Range.ULTRASOUND)
        elif ch == CH_TOF_FL:
            # VL53L0X の LONG_RANGE 設定で約 2m (融合の tof_fl/fr 想定・sim の DIAG_MAX と同じ)
            self._publish_range(self.pub_tof_fl, 'tof_fl', value,
                                min_r=0.04, max_r=2.00, fov=0.44)
        elif ch == CH_TOF_FR:
            self._publish_range(self.pub_tof_fr, 'tof_fr', value,
                                min_r=0.04, max_r=2.00, fov=0.44)
        elif ch == CH_SONAR_REAR:
            self._publish_range(self.pub_sonar_rear, 'sonar_rear', value,
                                min_r=0.02, max_r=4.00, fov=0.26,
                                rtype=Range.ULTRASOUND)
        elif ch == CH_RPM:
            self._handle_rpm(value)
        elif ch == CH_STATUS:
            self.status_bits = value
        elif ch in (CH_STEER_CENTER, CH_STEER_MIN, CH_STEER_MAX):
            self.fw_steer[ch] = value
        elif ch == CH_VERSION:
            self.fw_version = value
            # Nano が (再) 起動した。舵の設定を送り直す (EEPROM に同じ値があれば Nano は書き込まない)
            if value >= 0x0370:
                self._send_steer_config()
            if value == FW_VERSION_EXPECTED:
                self.get_logger().info(f"Arduino FW version: 0x{value:04X}")
            elif value in FW_VERSION_COMPATIBLE and self.rpm_model:
                self.get_logger().warn(f"Arduino FW は 0x{value:04X}。見積もり (rpm_model) では今までどおり動く。"
                                       f"後輪センサで走るには 0x{FW_VERSION_REAR_WHEEL:04X} が要る")
            elif value in FW_VERSION_COMPATIBLE:
                self.get_logger().error(f"Arduino FW が 0x{value:04X} なので、後輪センサでは走らせません (スロットル 0)。"
                                        f"minicar_fw_2026.ino (0x{FW_VERSION_REAR_WHEEL:04X}) を書き込むこと")
            else:
                self.get_logger().error(
                    f"Arduino FW のバージョンが違う: 0x{value:04X} "
                    f"(期待 0x{FW_VERSION_EXPECTED:04X})。"
                    f"minicar_fw_2026.ino を書き込み直すこと。")
        else:
            # 未知チャンネル = FW とこのノードのプロトコルがずれている
            self.get_logger().warn(
                f"未知のチャンネル 0x{ch:02X} を受信 (FW 不一致?)",
                throttle_duration_sec=5.0)

    def _steer_config_wanted(self):
        return (self.steer_center, min(self.steer_left, self.steer_right), max(self.steer_left, self.steer_right))

    def _send_steer_config(self):
        c, lo, hi = self._steer_config_wanted()
        self.send_frame(CMD_STEER_MIN, lo)
        self.send_frame(CMD_STEER_MAX, hi)
        self.send_frame(CMD_STEER_CENTER, c)
        # 返事 (CH_STEER_*) は 1 つ送るごとに 3 つ届き途中は食い違うので、少し待ってから 1 回だけ確かめる
        if getattr(self, '_steer_check_timer', None) is not None:
            self.destroy_timer(self._steer_check_timer)
        self._steer_check_timer = self.create_timer(1.5, self._check_steer_config)

    def _check_steer_config(self):
        self.destroy_timer(self._steer_check_timer)
        self._steer_check_timer = None
        got = (self.fw_steer.get(CH_STEER_CENTER), self.fw_steer.get(CH_STEER_MIN), self.fw_steer.get(CH_STEER_MAX))
        if got == self._steer_config_wanted():
            self.get_logger().info(f'Nano の舵の設定: 中立 {got[0]} / 端 {got[1]}〜{got[2]} us')
        else:
            self.get_logger().error(f'Nano の舵の設定 {got} が hw_params {self._steer_config_wanted()} と違う '
                                    f'(範囲 1000〜2200 us の外は Nano が受け付けない)')

    # =================================================================
    # センサ変換
    # =================================================================
    def _publish_range(self, pub, frame_id, mm, min_r, max_r, fov,
                       rtype=Range.INFRARED):
        if self.ranges_off and frame_id.startswith(self.ranges_off):
            return
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.radiation_type = rtype
        msg.field_of_view = fov
        msg.min_range = min_r
        msg.max_range = max_r
        # 無効値は +inf として publish する。
        # max_range を入れると「壁がその距離にある」と誤解釈されるため。
        msg.range = float('inf') if mm == INVALID else mm / 1000.0
        pub.publish(msg)

    def cb_yaw_rate(self, msg: Float32):
        self._yaw_rate = float(msg.data)
        self._yaw_rate_t = time.monotonic()

    def _handle_rpm(self, pulses):
        now = time.monotonic()
        dt = min(0.2, now - self.last_rpm_time) if self.last_rpm_time is not None else 0.0
        self.last_rpm_time = now
        self._pulse_total = (self._pulse_total + pulses) & 0xFFFFFFFF
        self.pub_pulses.publish(UInt32(data=self._pulse_total))

        span = float(self.thr_max - self.thr_neutral)
        thr = (self.cur_thr_us - self.thr_neutral) / span if span else 0.0
        if self.rpm_model:
            # スロットルからの見積もり。式は rpm_model_kind (minicar_common/wheel_speed_model.py)
            model_v = self._model.step(thr, self._cmd_steer_norm, dt)
            self.wheel_speed_mps = model_v
            ds = model_v * dt
        else:
            wz = self._yaw_rate
            if self.rear.y_w and now - self._yaw_rate_t > YAW_RATE_TIMEOUT_S:
                wz = 0.0
                self.get_logger().warn('/imu/yaw_rate が来ません。車体の中心へ直さず、後輪の距離をそのまま出します',
                                       throttle_duration_sec=5.0)
            dropped = self.rear.dropped
            ds = self.rear.step(pulses, thr, wz, dt, self._brake_only)
            if self.rear.dropped != dropped:
                self.get_logger().warn(f'あり得ない速さの本数を捨てました ({self.rear.dropped - dropped} 本)', throttle_duration_sec=1.0)
            self.wheel_speed_mps = self.rear.v
            old = self.guard.state
            thr_out, brake_only = self.guard.step(pulses, self._cmd_thr_norm, self.rear, dt)
            self._guard_out = (thr_out, brake_only) if self.guard.state != self.guard.OK else None
            if self.guard.state != old:
                if self.guard.state == self.guard.CUT:
                    self.get_logger().warn('アクセルを開けても後輪が回っていません。アクセルを切ってブレーキにします')
                elif self.guard.state == self.guard.FAULT:
                    self.get_logger().error('脱出でも後輪が 1 本も数えられません。故障とみて走行をやめます '
                                            '(センサの向き・配線・帯を確認。直したら disarm かブリッジの起動し直しで戻る)')

        msg = Float32()
        msg.data = float(ds)
        self.pub_wheel.publish(msg)

    # =================================================================
    # 指令
    # =================================================================
    def cb_arm(self, msg: Bool):
        self.armed = bool(msg.data)
        self.send_frame(CMD_ARM, 1 if self.armed else 0)
        self.get_logger().info(f"ARM = {self.armed}")

    def cb_actuator(self, msg: DriveCommand):
        if msg.disarm:
            self.armed = False
            self.guard.reset()
            self._guard_out = None
            self._cmd_thr_norm = 0.0
            self.send_frame(CMD_ARM, 0)
            self._write_pwm(self.steer_center, self.thr_neutral)
            self.last_cmd_time = time.monotonic()
            return

        if not self.armed:
            self.armed = True
            self.send_frame(CMD_ARM, 1)

        steer = max(-self.steer_limit, min(self.steer_limit, float(msg.steer_norm)))
        thr = max(-1.0, min(1.0, float(msg.throttle_norm)))
        if msg.brake:
            thr = 0.0
        # 後輪センサがあっても上限を掛ける。融合の速さが実際より小さく出ると速度制御がスロットルを開け続けるため (2026-10-29 の衝突)
        thr = min(thr, self.rpm_model_max_thr)
        self._cmd_thr_norm = thr
        brake_only = False
        if self._guard_out is not None:
            thr, brake_only = self._guard_out
        if not self.rpm_model and self.fw_version < FW_VERSION_REAR_WHEEL:
            thr, brake_only = 0.0, False          # ブレーキだけの指令が効かないので、後輪センサでは走らせない

        if self._rpm_lost:
            thr, brake_only = 0.0, False

        # 左右で PWM レンジが非対称なサーボに対応するため片側ずつ補間する
        if steer >= 0.0:
            steer_us = self.steer_center + steer * (self.steer_left - self.steer_center)
        else:
            steer_us = self.steer_center + (-steer) * (self.steer_right - self.steer_center)

        if thr >= 0.0:
            thr_us = self.thr_neutral + thr * (self.thr_max - self.thr_neutral)
        else:
            thr_us = self.thr_neutral + (-thr) * (self.thr_min - self.thr_neutral)

        self._cmd_steer_norm = steer
        self._set_brake_only(brake_only)
        self._write_pwm(int(round(steer_us)), int(round(thr_us)))
        self.last_cmd_time = time.monotonic()

    def _set_brake_only(self, on):
        if on != self._brake_only:
            self._brake_only = on
            self.send_frame(CMD_BRAKE_ONLY, 1 if on else 0)

    def _write_pwm(self, steer_us, thr_us):
        self.cur_steer_us = steer_us
        self.cur_thr_us = thr_us
        self.send_frame(CMD_STEER, steer_us)
        self.send_frame(CMD_THROTTLE, thr_us)

    def tick_heartbeat(self):
        self.send_frame(CMD_HEARTBEAT, 0)

    # =================================================================
    # ステータス
    # =================================================================
    def publish_status(self):
        m = VehicleStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.armed = bool(self.status_bits & ST_ARMED)
        m.failsafe = bool(self.status_bits & ST_FAILSAFE)
        m.tof_left_ok = bool(self.status_bits & ST_TOF_L_OK)
        m.tof_right_ok = bool(self.status_bits & ST_TOF_R_OK)
        m.sonar_ok = bool(self.status_bits & ST_SONAR_OK)
        m.rpm_ok = bool(self.status_bits & ST_RPM_OK) and (self.rpm_model or (self.guard.state != self.guard.FAULT and not self._rpm_lost))
        m.tof_fl_ok = bool(self.status_bits & ST_TOF_FL_OK)
        m.tof_fr_ok = bool(self.status_bits & ST_TOF_FR_OK)
        m.sonar_rear_ok = bool(self.status_bits & ST_SONAR_R_OK)
        m.steer_pwm_us = int(self.cur_steer_us)
        m.throttle_pwm_us = int(self.cur_thr_us)
        m.wheel_speed_mps = float(self.wheel_speed_mps)
        m.frame_errors = int(self.frame_errors)
        m.checksum_errors = int(self.checksum_errors)
        m.link_hz = float(self.link_hz)
        self.pub_status.publish(m)

    def destroy_node(self):
        # 終了時は必ず中立 + ディスアーム
        try:
            self.send_frame(CMD_ARM, 0)
            self._write_pwm(self.steer_center, self.thr_neutral)
        except Exception:  # noqa: BLE001
            pass
        if self.ser is not None:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():      # SIGINT では rclpy 側が先に shutdown 済み
            rclpy.shutdown()


if __name__ == '__main__':
    main()
