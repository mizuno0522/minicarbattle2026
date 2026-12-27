#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""走行中に 787B のエンジン音を鳴らす (PulseAudio の既定の出力 = Bluetooth スピーカー A106Pro など)。

  /actuator_cmd (DriveCommand)   throttle_norm → アクセル開度 (throttle_full で全開)。brake・負のスロットル → ブレーキ
  /imu/pitch (Float32)            待機中に運ばれて置かれたら、発進まで自動で空ぶかし (idle_rev:=false で切る)
  /vehicle_status (VehicleStatus) wheel_speed_mps → 車速 (speed_full_mps で 787B の最高速)。
                                  届いていなければ指令から車速を見積もる (minicar_common.wheel_speed_model、hw_params と同じ値)

合成は minicar_common.engine_synth。音を出すだけで、車の制御には何も出さない (購読だけ)。
  ros2 run minicar_hw engine_sound_node.py --ros-args -p volume:=0.8
  ros2 launch minicar_hw hw.launch.py engine_sound:=true
"""
import ctypes
import subprocess
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import Float32
from minicar_msgs.msg import DriveCommand, VehicleStatus
from minicar_common.engine_synth import EngineSynth, IdleRev, StartSet, SR, BLOCK
from minicar_common.wheel_speed_model import ThrottleSpeedModel


class PulseOut:
    """libpulse-simple で再生する (追加のパッケージ不要)。write() は再生が追いつくまで待つので、それで合成の速さが決まる"""

    class _Spec(ctypes.Structure):
        _fields_ = [('format', ctypes.c_int), ('rate', ctypes.c_uint32), ('channels', ctypes.c_uint8)]

    class _Attr(ctypes.Structure):
        _fields_ = [('maxlength', ctypes.c_uint32), ('tlength', ctypes.c_uint32), ('prebuf', ctypes.c_uint32),
                    ('minreq', ctypes.c_uint32), ('fragsize', ctypes.c_uint32)]

    def __init__(self, rate, latency_ms, device=None, name='minicar engine'):
        self.lib = ctypes.CDLL('libpulse-simple.so.0')
        self.lib.pa_simple_new.restype = ctypes.c_void_p
        self.lib.pa_simple_write.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_int)]
        self.lib.pa_simple_get_latency.restype = ctypes.c_uint64
        self.lib.pa_simple_get_latency.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int)]
        self.lib.pa_simple_free.argtypes = [ctypes.c_void_p]
        spec = self._Spec(3, rate, 1)                           # PA_SAMPLE_S16LE, モノラル
        tl = int(rate * 2 * latency_ms / 1000)
        none = ctypes.c_uint32(-1).value
        attr = self._Attr(none, tl, none, none, none)
        err = ctypes.c_int(0)
        self.s = self.lib.pa_simple_new(None, name.encode(), 1, device.encode() if device else None, b'engine',
                                        ctypes.byref(spec), None, ctypes.byref(attr), ctypes.byref(err))
        if not self.s:
            raise RuntimeError(f'PulseAudio に接続できない (error {err.value})。ユーザーのセッションで pulseaudio が動いているか')

    def write(self, x):
        data = (np.clip(x, -1, 1) * 32767).astype('<i2').tobytes()
        err = ctypes.c_int(0)
        if self.lib.pa_simple_write(self.s, data, len(data), ctypes.byref(err)) < 0:
            raise RuntimeError(f'pa_simple_write error {err.value}')

    def latency_ms(self):
        err = ctypes.c_int(0)
        return self.lib.pa_simple_get_latency(self.s, ctypes.byref(err)) / 1000.0

    def close(self):
        if self.s:
            self.lib.pa_simple_free(self.s)
            self.s = None


def set_bluetooth_volume(percent, device=''):
    """Bluetooth スピーカーの音量を設定する (それ以外の出力には触らない)。設定した出力の名前を返す。無ければ None"""
    run = lambda *a: subprocess.run(['pactl', *a], capture_output=True, text=True, timeout=3.0, check=True).stdout.strip()
    try:
        sink = device or run('get-default-sink')
        if not sink.startswith('bluez_sink.'):
            return None
        run('set-sink-volume', sink, f'{int(max(0, min(100, percent)))}%')
        return sink
    except (OSError, subprocess.SubprocessError):
        return None


class EngineSoundNode(Node):
    def __init__(self):
        super().__init__('engine_sound')
        d = self.declare_parameter
        d('volume', 1.0)
        d('throttle_full', 0.38)         # この throttle_norm を全開とみなす (hw_params の rpm_model_max_throttle)
        d('speed_full_mps', 3.0)         # この車速を 787B の最高速 (5 速レッドゾーン) とみなす
        d('speaker', 'small')            # small: 小型スピーカー向けの仕上げ、full: そのまま
        d('voice', 'b787_live')          # b787: sim と同じ音色 / b787_raw: 荒いアイドルと甲高い吹け上がり
        d('latency_ms', 60.0)            # PulseAudio に溜める長さ (Bluetooth はこれに 150〜250 ms ほど加わる)
        d('sink_volume', 70)             # Bluetooth スピーカーの音量 [%]。70 = A106Pro が割れない上限 (2026-12-27 に耳で確認、volume 1.5 のとき)。0 = 変えない
        d('device', '')                  # 空なら PulseAudio の既定の出力
        d('cmd_timeout_s', 0.25)         # 指令が途絶えたらアクセルを戻す (ブリッジの cmd_timeout_s と同じ)
        d('status_timeout_s', 0.5)       # /vehicle_status がこれより古ければ指令から車速を見積もる
        d('engine_off_when_disarmed', False)
        d('idle_rev', True)              # スタート位置に置いてから発進まで、自動で空ぶかしする (音だけ)。途中でも ros2 param set で切り替えられる
        p = lambda n: self.get_parameter(n).value
        self.thr_full = max(0.05, float(p('throttle_full')))
        self.v_full = max(0.1, float(p('speed_full_mps')))
        self.cmd_timeout = float(p('cmd_timeout_s'))
        self.status_timeout = float(p('status_timeout_s'))
        self.off_disarmed = bool(p('engine_off_when_disarmed'))
        self.start_set, self.standby = StartSet(), False
        self.idle_rev = IdleRev() if bool(p('idle_rev')) else None

        self.lock = threading.Lock()
        self.thr = 0.0
        self.brake = False
        self.armed = True
        self.t_cmd = self.t_status = 0.0
        self.v_status = 0.0
        self.model = ThrottleSpeedModel(kind='lag', gain=9.0, offset=0.045, v_max=3.05, coast_decel=0.6, brake_gain=3.5)
        self.synth = EngineSynth(SR, voice=str(p('voice')), volume=float(p('volume')), speaker=str(p('speaker')))
        self.out = PulseOut(SR, float(p('latency_ms')), str(p('device')) or None)

        if int(p('sink_volume')) > 0:
            sink = set_bluetooth_volume(int(p('sink_volume')), str(p('device')))
            if sink:
                self.get_logger().info(f'スピーカーの音量を {int(p("sink_volume"))}% にした ({sink})')
            else:
                self.get_logger().warn('Bluetooth スピーカーが既定の出力になっていない。電源と接続を確かめる (音量は変えていない)')

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(DriveCommand, '/actuator_cmd', self.cb_cmd, qos)
        self.create_subscription(VehicleStatus, '/vehicle_status', self.cb_status, qos)
        self.qos, self.sub_pitch = qos, None
        self.create_timer(0.5, self.watch_pitch)
        self.add_on_set_parameters_callback(self.cb_params)

        self.running = True
        self.th = threading.Thread(target=self.audio_loop, daemon=True)
        self.th.start()
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'787B の音を鳴らす (全開 throttle {self.thr_full:.2f}・最高速 {self.v_full:.2f} m/s・'
                               f'音色 {p("voice")}・スピーカー {p("speaker")}・音量 {p("volume")})')

    def cb_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'volume':
                self.synth.volume = float(prm.value)
            elif prm.name == 'throttle_full':
                self.thr_full = max(0.05, float(prm.value))
            elif prm.name == 'speed_full_mps':
                self.v_full = max(0.1, float(prm.value))
            elif prm.name == 'idle_rev':
                self.idle_rev = IdleRev() if prm.value else None
        return SetParametersResult(successful=True)

    def watch_pitch(self):
        """/imu/pitch (約 100 Hz) は待機中だけ受け取る (運んだ・置いたを見分けるため)。走行中は CPU を使わない"""
        want = self.standby and self.idle_rev is not None
        if want and self.sub_pitch is None:
            self.sub_pitch = self.create_subscription(Float32, '/imu/pitch', self.cb_pitch, self.qos)
        elif not want and self.sub_pitch is not None:
            self.destroy_subscription(self.sub_pitch)
            self.sub_pitch = None
            self.start_set.update(time.monotonic(), False, 0.0)

    def cb_pitch(self, m: Float32):
        was = self.start_set.is_set
        now = self.start_set.update(time.monotonic(), self.standby, float(m.data))
        if now != was:
            self.get_logger().info('スタート位置に置かれた → 発進まで空ぶかし' if now else '空ぶかしをやめる')

    def cb_cmd(self, m: DriveCommand):
        with self.lock:
            if m.disarm:
                self.thr, self.brake, self.armed = 0.0, False, False
            else:
                self.thr = max(-1.0, min(1.0, float(m.throttle_norm)))
                self.brake = bool(m.brake)
                self.armed = True
            self.standby = bool(m.disarm)
            self.t_cmd = time.monotonic()

    def cb_status(self, m: VehicleStatus):
        with self.lock:
            self.v_status = abs(float(m.wheel_speed_mps))
            self.armed = bool(m.armed)
            self.t_status = time.monotonic()

    def _inputs(self, dt):
        now = time.monotonic()
        with self.lock:
            thr = self.thr if now - self.t_cmd < self.cmd_timeout else 0.0
            brake_flag = self.brake
            brake = brake_flag or thr < -0.02
            fresh = now - self.t_status < self.status_timeout
            v_st, armed = self.v_status, self.armed
        # 車速の見積もりはいつも回しておく (/vehicle_status が途絶えたときにすぐ切り替えられるように)
        v_model = abs(self.model.step(0.0 if brake_flag else min(thr, self.thr_full), 0.0, dt))   # ブリッジと同じ: brake なら 0
        v = v_st if fresh else v_model
        pedal = max(0.0, thr) / self.thr_full
        running = armed or not self.off_disarmed
        return pedal, brake, v / self.v_full, running

    def audio_loop(self):
        dt = BLOCK / SR
        try:
            while self.running:
                pedal, brake, frac, running = self._inputs(dt)
                rev = self.idle_rev
                if rev and not (running and self.standby and self.start_set.is_set):
                    rev.reset()
                elif rev:
                    p_rev = rev.step(dt, pedal, frac)
                    if p_rev > pedal:
                        pedal, brake = p_rev, False          # 停車中はブレーキの指令が出ていても空ぶかしを鳴らす
                self.synth.set_input(pedal, brake, frac, running)
                self.out.write(self.synth.render(BLOCK))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'音の再生が止まった: {e}')

    def report(self):
        s = self.synth
        self.get_logger().info(f'rpm {s.rpm:5.0f}  {s.gear} 速  開度 {s.pedal:.2f}  車速 {s.frac * self.v_full:.2f} m/s  '
                               f'遅れ {self.out.latency_ms():.0f} ms', throttle_duration_sec=5.0)

    def destroy_node(self):
        self.running = False
        self.th.join(timeout=1.0)
        self.out.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EngineSoundNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
