#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""実走の bag の /actuator_cmd と /vehicle_status から、engine_sound_node と同じ対応づけで 787B の音を WAV にする (聴いて確かめる用)。

  python3 tools/engine_sound_bag.py ~/bags/20261108_140742_qualify --out /tmp/run.wav [--start 0 --seconds 30] [--png]
"""
import argparse
import os

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message

from minicar_msgs.msg import DriveCommand, VehicleStatus
from minicar_common.engine_synth import EngineSynth, SR, BLOCK, write_wav
from minicar_common.wheel_speed_model import ThrottleSpeedModel


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/actuator_cmd', '/vehicle_status']))
    ev = []
    while r.has_next():
        topic, data, t = r.read_next()
        ev.append((t * 1e-9, topic, deserialize_message(data, DriveCommand if topic == '/actuator_cmd' else VehicleStatus)))
    ev.sort(key=lambda e: e[0])
    return ev


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out', default='/tmp/engine_bag.wav')
    ap.add_argument('--start', type=float, default=0.0)
    ap.add_argument('--seconds', type=float, default=0.0, help='0 = 最後まで')
    ap.add_argument('--throttle-full', type=float, default=0.38)
    ap.add_argument('--speed-full', type=float, default=3.0)
    ap.add_argument('--speaker', default='small')
    ap.add_argument('--voice', default='b787_live')
    ap.add_argument('--png', action='store_true')
    a = ap.parse_args()
    ev = read(os.path.expanduser(a.bag))
    if not ev:
        raise SystemExit('/actuator_cmd も /vehicle_status も入っていない')
    t0 = ev[0][0] + a.start
    t1 = ev[-1][0] if a.seconds <= 0 else t0 + a.seconds
    syn = EngineSynth(SR, voice=a.voice, speaker=a.speaker)
    model = ThrottleSpeedModel(kind='lag', gain=9.0, offset=0.045, v_max=3.05, coast_decel=0.6, brake_gain=3.5)
    dt = BLOCK / SR
    thr, brake, armed, t_cmd, v_st, t_st = 0.0, False, True, -9.0, 0.0, -9.0
    i, t, out, log = 0, ev[0][0], [], []
    while t < t1:
        while i < len(ev) and ev[i][0] <= t:
            _, topic, m = ev[i]
            if topic == '/actuator_cmd':
                if m.disarm:
                    thr, brake = 0.0, False
                else:
                    thr, brake = max(-1.0, min(1.0, float(m.throttle_norm))), bool(m.brake)
                t_cmd = ev[i][0]
            else:
                v_st, armed, t_st = abs(float(m.wheel_speed_mps)), bool(m.armed), ev[i][0]
            i += 1
        th = thr if t - t_cmd < 0.25 else 0.0
        v_model = abs(model.step(0.0 if brake else min(th, a.throttle_full), 0.0, dt))
        v = v_st if t - t_st < 0.5 else v_model
        if t < t0 - 10.0:                                  # 区間の 10 秒前までは車速の見積もりだけ進める
            t += dt
            continue
        syn.set_input(max(0.0, th) / a.throttle_full, brake or th < -0.02, v / a.speed_full)
        y = syn.render(BLOCK)
        if t >= t0:
            out.append(y)
            log.append((t - t0, th, v, syn.rpm, syn.gear))
        t += dt
    x = np.concatenate(out)
    write_wav(a.out, x)
    L = np.array(log)
    print(f'wrote {a.out} ({len(x) / SR:.1f} s)  スロットル 最大 {L[:, 1].max():.2f}・車速 最大 {L[:, 2].max():.2f} m/s・'
          f'rpm {L[:, 3].min():.0f}〜{L[:, 3].max():.0f}・ギア {int(L[:, 4].min())}〜{int(L[:, 4].max())}')
    for k in range(0, len(L), int(2.0 / dt)):
        print(f'  {L[k, 0]:5.1f} s  thr {L[k, 1]:+.2f}  v {L[k, 2]:.2f} m/s  rpm {L[k, 3]:5.0f}  {int(L[k, 4])} 速')
    if a.png:
        import sys
        sys.path.insert(0, os.path.expanduser('~/jetracer/jetracer_sim/tools'))
        from engine_sound import spectrogram_png
        spectrogram_png(os.path.splitext(a.out)[0] + '.png', x, SR, os.path.basename(a.bag))


if __name__ == '__main__':
    main()
