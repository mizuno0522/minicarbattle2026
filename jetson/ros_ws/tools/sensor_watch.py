#!/usr/bin/env python3
"""ToF 4 本と超音波 2 本の現在値を 1 秒ごとに表示する (ROS 不要)。

usage: sensor_watch.py [秒数]     (省略時は Ctrl-C まで)

Nano へは何も指令しない (ESC・サーボは動かない)。arduino_bridge と同時には
使えない (同じ Nano の USB を読むため)。値は 1 秒間の中央値 [mm]、
`----` は無効値 (0xFFFF)、`なし` はフレームが 1 つも来なかった。
"""
import statistics
import sys
import termios
import time

import serial
from minicar_common.serial_ports import nano_port

STX, ETX, INVALID = 0x02, 0x03, 0xFFFF
COLS = [(0x17, '左前45'), (0x18, '右前45'), (0x11, '左90'), (0x12, '右90'),
        (0x13, '超音波前'), (0x1B, '超音波後')]
ST_BITS = {0x17: 7, 0x18: 8, 0x11: 2, 0x12: 3, 0x13: 4, 0x1B: 11}

dur = float(sys.argv[1]) if len(sys.argv) > 1 else float('inf')
ser = serial.Serial(nano_port(), 115200, timeout=0)
a = termios.tcgetattr(ser.fd)
a[2] &= ~termios.HUPCL          # 閉じても DTR を落とさない (次に開いたとき Nano を再起動させない)
termios.tcsetattr(ser.fd, termios.TCSANOW, a)

buf = bytearray()
vals = {ch: [] for ch, _ in COLS}
status = None
t0 = t_last = time.monotonic()
print('  時刻  ' + ''.join(f'{name:>9s}' for _, name in COLS) + '   [mm]  (* = 初期化失敗)', flush=True)
try:
    while time.monotonic() - t0 < dur:
        buf.extend(ser.read(4096))
        while len(buf) >= 6:
            if buf[0] != STX or buf[5] != ETX or buf[4] != (STX ^ buf[1] ^ buf[2] ^ buf[3]):
                del buf[0]
                continue
            ch, v = buf[1], (buf[2] << 8) | buf[3]
            del buf[:6]
            if ch in vals:
                vals[ch].append(v)
            elif ch == 0x15:
                status = v
        now = time.monotonic()
        if now - t_last >= 1.0:
            t_last = now
            cells = []
            for ch, _ in COLS:
                v = vals[ch]
                good = [x for x in v if x != INVALID]
                if not v:
                    s = 'なし'
                elif len(good) * 2 < len(v):
                    s = '----'
                else:
                    s = f'{statistics.median(good):.0f}'
                if status is not None and not status & (1 << ST_BITS[ch]):
                    s += '*'
                cells.append(f'{s:>10s}')
                v.clear()
            print(f'{now - t0:6.0f}s ' + ''.join(cells), flush=True)
        time.sleep(0.005)
except KeyboardInterrupt:
    pass
finally:
    ser.close()
