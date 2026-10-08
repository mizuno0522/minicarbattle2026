#!/usr/bin/env python3
"""実機ハードウェアの一括チェック (ROS 不要・アクチュエータは動かさない)。

usage: hw_check.py [--reset-nano]

見るもの: Jetson 本体 / ネットワーク / LiDAR (SCIP 直結) / IMU (i2c-1 0x68) /
CSI カメラ / Nano 経由の ToF x4・超音波 x2・RPM。
arduino_bridge・urg_node・camera_node が動いているあいだは使えない (同じ装置を掴むため)。
--reset-nano を付けると DTR で Nano を再起動して ToF の初期化からやり直す
(ESC が入っていると無信号の警告音が 1〜2 秒鳴る)。
I2C はバス 1 の 0x68 だけを触る (全バス走査は Jetson が落ちるのでしない)。
"""
import glob
import math
import os
import socket
import statistics as st
import struct
import subprocess
import sys
import tempfile
import termios
import time

RES = []


def rep(name, verdict, detail):
    RES.append((name, verdict, detail))
    print(f'[{verdict:^4s}] {name}: {detail}', flush=True)


def sh(cmd):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=30).stdout
    except Exception as e:  # noqa: BLE001
        return f'ERR {e}'


# ---------------------------------------------------------------- Jetson
def check_system():
    temps = []
    for f in glob.glob('/sys/devices/virtual/thermal/thermal_zone*/temp'):
        try:
            temps.append(int(open(f).read()) / 1000)
        except Exception:  # noqa: BLE001
            pass
    vin = cur = None
    for d in glob.glob('/sys/bus/i2c/drivers/ina3221/*/hwmon/hwmon*'):
        try:
            vin = int(open(d + '/in1_input').read()) / 1000
            cur = int(open(d + '/curr1_input').read()) / 1000
        except Exception:  # noqa: BLE001
            pass
    s = os.statvfs('/')
    used = 100 * (1 - s.f_bavail / s.f_blocks)
    mode = sh('nvpmodel -q').replace('\n', ' ').strip()
    tmax = max(temps) if temps else float('nan')
    ok = tmax < 80 and (vin is None or vin > 4.75) and used < 90
    rep('Jetson', 'OK' if ok else 'NG',
        f'最高 {tmax:.0f}℃ / 入力 {vin}V {cur}A / ディスク {used:.0f}% / {mode} / 稼働 {sh("uptime -p").strip()}')
    eth = sh('ethtool enP8p1s0')
    wifi = sh('iw dev wlP1p1s0 link')
    sig = [l.split(':')[1].strip() for l in wifi.splitlines() if 'signal' in l]
    link = 'Link detected: yes' in eth
    rep('ネットワーク', 'OK' if link else 'NG',
        f'有線リンク {"あり" if link else "なし"} / Wi-Fi {sig[0] if sig else "未接続"}')


# ---------------------------------------------------------------- LiDAR
def check_lidar():
    try:
        s = socket.create_connection(('192.168.0.10', 10940), timeout=3)
    except Exception as e:  # noqa: BLE001
        rep('LiDAR', 'NG', f'192.168.0.10:10940 に繋がらない ({e})')
        return None
    s.settimeout(3)
    f = s.makefile('rb')

    def rd():
        out = []
        while True:
            l = f.readline()
            if l in (b'\n', b''):
                break
            out.append(l.rstrip(b'\n'))
        return out

    try:
        s.sendall(b'VV\n'); vv = rd()
        s.sendall(b'II\n'); ii = rd()
        prod = next((l.decode()[5:].split(';')[0] for l in vv if l.startswith(b'PROD')), '?')
        stat = next((l.decode()[5:].split(';')[0] for l in ii if l.startswith(b'STAT')), '?')
        s.sendall(b'BM\n'); rd()
        time.sleep(0.3)
        t0 = time.time()
        s.sendall(b'MD0000216001040\n'); rd()
        scans = []
        for _ in range(40):
            L = rd()
            if len(L) < 4:
                continue
            data = b''.join(l[:-1] for l in L[3:])
            scans.append([((data[i] - 0x30) << 12) | ((data[i + 1] - 0x30) << 6) | (data[i + 2] - 0x30)
                          for i in range(0, len(data) - 2, 3)])
        dt = time.time() - t0
        s.sendall(b'QT\n'); time.sleep(0.2)
    except Exception as e:  # noqa: BLE001
        rep('LiDAR', 'NG', f'応答が途中で切れた ({e})')
        return None
    finally:
        s.close()
    if not scans:
        rep('LiDAR', 'NG', 'スキャンが取れない')
        return None
    d = scans[-1]
    valid = [x for x in d if 20 <= x < 60000]
    hz = len(scans) / dt
    near = [(i - 1080) / 8 for i, x in enumerate(d) if 20 <= x < 350 and abs(i - 1080) < 100 * 8]
    ok = len(d) == 2161 and hz > 35 and 'normally' in stat
    rep('LiDAR', 'OK' if ok else 'NG',
        f'{prod} / {stat} / {hz:.1f}Hz・{len(d)} 点 (有効 {len(valid)})')
    if near:
        rep('LiDAR 視界', '注意',
            f'前方±100度の 0.35m 以内に {len(near)} 点 ({min(near):.0f}〜{max(near):.0f} 度)。車載物の写り込みか近くの物')

    def sect(a):
        v = [x for x in d[1080 + a * 8 - 24:1080 + a * 8 + 25] if 350 <= x < 60000]
        return st.median(v) / 1000 if v else None
    return {a: sect(a) for a in (0, 45, -45, 90, -90)}


# ---------------------------------------------------------------- IMU
def check_imu():
    try:
        import smbus2
        b = smbus2.SMBus(1)
        who = b.read_byte_data(0x68, 0x75)
        if b.read_byte_data(0x68, 0x6B) & 0x40:
            b.write_byte_data(0x68, 0x6B, 0x01)
            time.sleep(0.1)
        gs = [131, 65.5, 32.8, 16.4][(b.read_byte_data(0x68, 0x1B) >> 3) & 3]
        acs = [16384, 8192, 4096, 2048][(b.read_byte_data(0x68, 0x1C) >> 3) & 3]
        acc, gy, err = [], [], 0
        t0 = time.time()
        while time.time() - t0 < 2:
            try:
                v = struct.unpack('>7h', bytes(b.read_i2c_block_data(0x68, 0x3B, 14)))
            except OSError:
                err += 1
                continue
            acc.append([x / acs for x in v[:3]])
            gy.append([x / gs for x in v[4:]])
        am = [st.mean(c) for c in zip(*acc)]
        gm = [st.mean(c) for c in zip(*gy)]
        gsd = max(st.pstdev(c) for c in zip(*gy))
        norm = math.sqrt(sum(x * x for x in am))
        ok = who == 0x71 and err == 0 and 0.8 < norm < 1.2
        rep('IMU', 'OK' if ok else 'NG',
            f'WHO_AM_I=0x{who:02X} / {len(acc)} 回読み I2C エラー {err} / 加速度ノルム {norm:.3f}g / '
            f'ジャイロ平均 [{gm[0]:+.2f} {gm[1]:+.2f} {gm[2]:+.2f}]dps (sd 最大 {gsd:.2f})')
    except Exception as e:  # noqa: BLE001
        rep('IMU', 'NG', f'i2c-1 0x68 が読めない ({e})')


# ---------------------------------------------------------------- カメラ
def check_camera():
    if not os.path.exists('/dev/video0'):
        rep('カメラ', 'NG', '/dev/video0 が無い (device-tree オーバーレイ未適用かケーブル抜け)')
        return
    tmp = tempfile.mkdtemp(prefix='hwcheck_')
    t0 = time.time()
    subprocess.run(
        'gst-launch-1.0 -q nvarguscamerasrc sensor-id=0 sensor-mode=4 num-buffers=30 ! '
        '"video/x-raw(memory:NVMM),width=1280,height=720,framerate=60/1" ! nvvidconv flip-method=2 ! '
        f'"video/x-raw,width=640,height=360" ! jpegenc ! multifilesink location={tmp}/f_%02d.jpg',
        shell=True, capture_output=True, timeout=30)
    files = sorted(glob.glob(tmp + '/f_*.jpg'))
    if len(files) < 30:
        rep('カメラ', 'NG', f'30 枚中 {len(files)} 枚しか撮れない')
        return
    import cv2
    im = cv2.imread(files[-1])
    ok = im is not None and 15 < im.mean() < 240 and im.std() > 8
    rep('カメラ', 'OK' if ok else 'NG',
        f'30 枚撮影 ({time.time() - t0:.1f}s) / {im.shape[1]}x{im.shape[0]} 平均輝度 {im.mean():.0f} sd {im.std():.0f} / {files[-1]}')


# ---------------------------------------------------------------- Nano
NAMES = [(0x17, 'ToF 左前45', 7, 0.0), (0x18, 'ToF 右前45', 8, 0.0), (0x11, 'ToF 左90', 2, 0.0),
         (0x12, 'ToF 右90', 3, 0.0), (0x13, '超音波 前', 4, 0.0), (0x1B, '超音波 後', 11, 0.0)]
LIDAR_REF = {0x17: 45, 0x18: -45, 0x11: 90, 0x12: -90, 0x13: 0}


def check_nano(ref):
    import serial
    try:
        ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0)
    except Exception as e:  # noqa: BLE001
        rep('Nano', 'NG', f'/dev/ttyUSB0 を開けない ({e})')
        return
    if '--reset-nano' in sys.argv:
        ser.dtr = False; time.sleep(0.2); ser.dtr = True
    a = termios.tcgetattr(ser.fd)
    a[2] &= ~termios.HUPCL
    termios.tcsetattr(ser.fd, termios.TCSANOW, a)
    time.sleep(0.3)
    ser.reset_input_buffer()
    buf = bytearray(); vals = {}; ferr = 0; first = None
    t0 = time.monotonic(); dur = 10.0 if '--reset-nano' in sys.argv else 6.0
    pinged = False
    while time.monotonic() - t0 < dur:
        now = time.monotonic() - t0
        if not pinged and now > dur - 3.0:
            ser.write(bytes([2, 5, 0, 0, 2 ^ 5, 3])); pinged = True     # PING → VERSION を返させる
        buf.extend(ser.read(4096))
        while len(buf) >= 6:
            if buf[0] != 2 or buf[5] != 3 or buf[4] != (2 ^ buf[1] ^ buf[2] ^ buf[3]):
                del buf[0]; ferr += 1
                continue
            ch, v = buf[1], (buf[2] << 8) | buf[3]
            del buf[:6]
            if first is None:
                first = now
            if now > dur - 5.0:                 # 起動直後を除いた最後の 5 秒を評価
                vals.setdefault(ch, []).append(v)
        time.sleep(0.005)
    ser.close()
    if first is None:
        rep('Nano', 'NG', 'フレームが 1 つも来ない')
        return
    ver = sorted(set(vals.get(0x16, [])))
    stt = vals.get(0x15, [])
    status = stt[-1] if stt else 0
    okv = ver == [0x0350]
    rep('Nano', 'OK' if okv and ferr < 12 else 'NG',
        f'FW {[hex(v) for v in ver]} (期待 0x350) / 同期ずれ {ferr} バイト / ステータス 0x{status:04X}'
        + (f' / 再起動後 {first:.1f}s で受信開始' if '--reset-nano' in sys.argv else ''))
    for ch, name, bit, _ in NAMES:
        v = vals.get(ch, [])
        good = [x for x in v if x != 0xFFFF]
        init = bool(status & (1 << bit))
        lref = ref.get(LIDAR_REF.get(ch)) if ref else None
        lr = f' / LiDAR 同方向 {lref:.2f}m' if lref else ''
        if not v:
            rep(name, 'NG', 'フレームなし')
        elif not init and name.startswith('ToF'):
            rep(name, 'NG', f'初期化失敗 (ステータスの OK ビットなし){lr}')
        elif len(good) < 0.5 * len(v):
            rep(name, '要確認', f'{len(v)} 中 有効 {len(good)} (対象が範囲外か測れていない){lr}')
        else:
            rep(name, 'OK', f'{len(v)} 中 有効 {len(good)} / 中央値 {st.median(good) / 1000:.3f}m '
                            f'(sd {st.pstdev(good):.0f}mm){lr}')
    rpm = vals.get(0x14, [])
    rep('RPM', 'OK' if rpm else 'NG', f'{len(rpm) / 5:.0f}Hz で受信、5 秒のパルス合計 {sum(rpm)} (静止中は 0 が正常)')


busy = sh('ps -eo args').splitlines()
# コマンド名で絞る (引数にこれらの名前を含むだけのシェルを巻き込まない)
busy = [l for l in busy if l.split()[:1] and os.path.basename(l.split()[0]) in ('urg_node_driver',)
        or (l.startswith(('python3 ', '/usr/bin/python3 ')) and len(l.split()) > 1 and os.path.basename(
            [a for a in l.split()[1:] if not a.startswith('-')][0] if [a for a in l.split()[1:] if not a.startswith('-')] else '')
            in ('arduino_bridge.py', 'camera_node.py', 'sensor_watch.py'))]
if busy:
    print('先に止めること:', *busy, sep='\n  ')
    sys.exit(1)
check_system()
ref = check_lidar()
check_imu()
check_camera()
check_nano(ref)
ng = [n for n, v, _ in RES if v == 'NG']
print(f"\n結果: NG {len(ng)} 件 {ng if ng else ''} / 要確認・注意 {sum(v in ('要確認', '注意') for _, v, _ in RES)} 件")
