#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""較正スクリプト共通の部品 (tools/calib/*.py から import する)。

  - 設定ファイルの場所 (ソースツリーの config。symlink-install なので install 側もこれを指す)
  - yaml の値の書き換え (コメントと並びを残したまま 1 行ずつ置き換える。.bak を残し差分を出す)
  - 安全確認 (車輪を浮かせたか)
  - ROS の購読・記録 (rclpy は使うときだけ import する。計算部分の単体テストに ROS を要らないように)
  - アクチュエータ: ROS (/actuator_cmd → arduino_bridge) と、シリアル直結 (bridge を止めて使う) の 2 通り。
    どちらも 終了時と Ctrl-C で必ずニュートラル・ステア中央を送る。

arduino_bridge には PWM [us] を直接送る口が無い (DriveCommand の steer_norm / throttle_norm を
起動時に読んだ steer_*_us / throttle_*_us で線形に us へ直すだけ。パラメータの変更コールバックも無いので
ros2 param set は効かない)。そこで ROS 経由では「狙いの us になる norm」を逆算して送る。
届くのは bridge の今の [right_us, left_us] / [min_us, max_us] の中だけなので、
それより外 (例: 端を広げたい) を試すときはシリアル直結 (--serial、bridge を止める) を使う。
FW 側でもステア・スロットルとも 1100〜1900 us にクランプされる (minicar_fw_2026.ino の STEER_MIN_US 等)。
"""

import datetime
import difflib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.normpath(os.path.join(HERE, '..', '..'))          # jetson/ros_ws
SRC = os.path.join(WS, 'src')
LOG_ROOT = os.path.expanduser(os.environ.get('CALIB_LOG_DIR', '~/calib_logs'))


def cfg_path(pkg, name):
    return os.path.join(SRC, pkg, 'config', name)


HW_PARAMS = cfg_path('minicar_hw', 'hw_params.yaml')
FUSION_YAML = cfg_path('minicar_fusion', 'fusion.yaml')
LOC_YAML = cfg_path('minicar_localization', 'localization.yaml')
MAG_YAML = cfg_path('minicar_localization', 'mag_calib.yaml')
ACCEL_YAML = cfg_path('minicar_localization', 'accel_calib.yaml')
PLANNING_YAML = cfg_path('minicar_planning', 'planning.yaml')
CONTROL_YAML = cfg_path('minicar_control', 'control.yaml')
SIM_YAML = cfg_path('minicar_sim', 'sim.yaml')

# FW のクランプ (minicar_fw_2026.ino)
FW_US_MIN = 1100
FW_US_MAX = 1900


# =====================================================================
# 表示
# =====================================================================
def banner(title):
    line = '=' * 64
    print(f"\n{line}\n {title}\n{line}")


def warn(msg):
    print(f"  ★警告: {msg}")


def info(msg):
    print(f"  {msg}")


def ask_yes(prompt, word='yes'):
    """'yes' と打たないと先へ進まない確認 (Enter だけでは通さない)。"""
    try:
        ans = input(f"{prompt} [{word} と入力 / それ以外で中止]: ").strip().lower()
    except EOFError:
        return False
    return ans == word


def ask_yn(prompt, default=None):
    while True:
        try:
            ans = input(f"{prompt} [y/n]: ").strip().lower()
        except EOFError:
            return default
        if ans in ('y', 'yes'):
            return True
        if ans in ('n', 'no'):
            return False
        if ans == '' and default is not None:
            return default


def wait_enter(prompt):
    try:
        input(f"{prompt} (Enter で開始 / Ctrl-C で中止) ")
    except EOFError:
        pass


def confirm_wheels_lifted(assume=False):
    """車輪が動く較正の前に必ず通す。"""
    print("\n  ┌─ 安全確認 ───────────────────────────────────────────┐")
    print("  │ 車体を台に載せ、**駆動輪が床から浮いている**こと。         │")
    print("  │ 車輪・ギヤの周りに指・ケーブルが無いこと。                 │")
    print("  │ 止めたいときは Ctrl-C (ニュートラル・中央を送って終わる)。 │")
    print("  └──────────────────────────────────────────────────────┘")
    if assume:
        print("  (--yes-lifted が指定されたので確認を省略)")
        return True
    return ask_yes("  車輪を浮かせましたか?")


def confirm_floor_drive(what, assume=False):
    print("\n  ┌─ 安全確認 (床の上を走る) ──────────────────────────────┐")
    print(f"  │ {what}")
    print("  │ 進む先・周りに人と物が無いこと。すぐ手で止められること。   │")
    print("  │ 止めたいときは Ctrl-C / Enter (ニュートラルを送る)。       │")
    print("  └──────────────────────────────────────────────────────┘")
    if assume:
        return True
    return ask_yes("  走らせてよいですか?")


# =====================================================================
# yaml の書き換え (コメントを残す)
# =====================================================================
_TOP_RE = re.compile(r'^([A-Za-z_][\w/]*)\s*:\s*(#.*)?$')


def fmt_value(v, digits=4):
    if isinstance(v, bool):
        return 'true' if v else 'false'
    if isinstance(v, (int, np.integer)):
        return str(int(v))
    if isinstance(v, (float, np.floating)):
        s = f"{float(v):.{digits}f}"
        if '.' in s:
            s = s.rstrip('0')
            if s.endswith('.'):
                s += '0'
        return s
    if isinstance(v, (list, tuple, np.ndarray)):
        return '[' + ', '.join(fmt_value(x, digits) for x in v) + ']'
    return str(v)


def set_yaml_scalar(text, key, value, section=None, digits=4):
    """`key: 値  # コメント` の値だけを置き換えた新しい本文を返す。

    section を与えると、その最上位キー (ノード名、例 'arduino_bridge') の下だけを探す。
    見つからない / 複数ある場合は ValueError (黙って違う所を書き換えない)。
    """
    lines = text.split('\n')
    key_re = re.compile(r'^(\s+)(' + re.escape(key) + r')(\s*:\s*)([^#]*?)(\s*)(#.*)?$')
    cur = None
    hits = []
    for i, ln in enumerate(lines):
        m = _TOP_RE.match(ln)
        if m:
            cur = m.group(1)
            continue
        if section is not None and cur != section:
            continue
        mk = key_re.match(ln)
        if mk and mk.group(4).strip() != '':
            hits.append((i, mk))
    if not hits:
        raise ValueError(f"キー '{key}' が見つかりません (section={section})")
    if len(hits) > 1:
        raise ValueError(f"キー '{key}' が {len(hits)} か所あります。section を指定してください")
    i, mk = hits[0]
    vs = fmt_value(value, digits)
    indent, k, colon, old, sp, comment = mk.groups()
    if comment:
        pad = max(1, len(old) + len(sp) - len(vs))
        lines[i] = f"{indent}{k}{colon}{vs}{' ' * pad}{comment}"
    else:
        lines[i] = f"{indent}{k}{colon}{vs}"
    return '\n'.join(lines)


def get_yaml_params(path, section):
    """ros2 の params yaml から section/ros__parameters を辞書で返す (無ければ {})。"""
    import yaml
    try:
        with open(path) as f:
            d = yaml.safe_load(f) or {}
        return dict((d.get(section) or {}).get('ros__parameters') or {})
    except FileNotFoundError:
        return {}


def show_diff(path, old, new):
    diff = difflib.unified_diff(old.splitlines(), new.splitlines(),
                                fromfile=path + ' (元)', tofile=path + ' (新)', lineterm='', n=1)
    out = '\n'.join(diff)
    print(out if out else '  (差分なし)')


def write_with_backup(path, new_text, dry_run=False):
    """元のファイルを <name>.<日時>.bak に残してから書く。差分を表示する。戻り値: bak のパス。"""
    with open(path) as f:
        old = f.read()
    banner(f"{'(書かない) ' if dry_run else ''}差分: {os.path.relpath(path, WS)}")
    show_diff(path, old, new_text)
    if old == new_text:
        info("変更なし。書き込みません。")
        return None
    if dry_run:
        info("--write が無いので書き込みません (書くときは --write を付けて再実行)。")
        return None
    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    bak = f"{path}.{stamp}.bak"
    shutil.copy2(path, bak)
    # symlink-install の install 側はこのファイルへのリンクなので、同じパスへ上書きする
    with open(path, 'w') as f:
        f.write(new_text)
    info(f"書き込みました: {path}")
    info(f"元のファイル: {bak}")
    return bak


def update_yaml_keys(path, updates, section=None, write=False, digits=4):
    """updates = {key: value} (または {(section, key): value}) をまとめて書き換える。"""
    with open(path) as f:
        text = f.read()
    new = text
    for k, v in updates.items():
        if isinstance(k, tuple):
            sec, key = k
        else:
            sec, key = section, k
        new = set_yaml_scalar(new, key, v, section=sec, digits=digits)
    return write_with_backup(path, new, dry_run=not write)


def restart_note(nodes):
    info("※ 値はノードの起動時に読まれる。書き換えたら " + ' / '.join(nodes)
         + " を再起動すること (symlink-install なので colcon build は不要)。")


# =====================================================================
# 記録の保存 (後から見直す・別の PC で解き直す用)
# =====================================================================
def session_dir():
    d = os.path.join(LOG_ROOT, datetime.datetime.now().strftime('%Y%m%d'))
    os.makedirs(d, exist_ok=True)
    return d


def save_session(tool, result, arrays=None):
    """結果 (json) と生データ (npz) を ~/calib_logs/<日付>/ に保存してパスを返す。"""
    try:
        d = session_dir()
        stamp = datetime.datetime.now().strftime('%H%M%S')
        base = os.path.join(d, f"{tool}_{stamp}")
        with open(base + '.json', 'w') as f:
            json.dump(result, f, ensure_ascii=False, indent=1, default=_json_default)
        if arrays:
            np.savez_compressed(base + '.npz', **{k: np.asarray(v) for k, v in arrays.items()})
        info(f"記録を保存: {base}.json" + (" / .npz" if arrays else ''))
        return base
    except Exception as e:      # noqa: BLE001  記録の失敗で較正を止めない
        warn(f"記録を保存できません: {e}")
        return None


def _json_default(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    return str(o)


# =====================================================================
# ROS
# =====================================================================
class RosIO:
    """rclpy のノード 1 つを裏のスレッドで回す。Ctrl-C は KeyboardInterrupt として main に返す
    (rclpy に SIGINT を取らせると context が先に落ちて、最後のニュートラルを送れなくなる)。"""

    def __init__(self, name='calib'):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        self.rclpy = rclpy
        dom = os.environ.get('ROS_DOMAIN_ID', '0')
        try:
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        except (ImportError, TypeError):
            rclpy.init()
        self.node = rclpy.create_node(name)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self._stop = False
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()
        info(f"ROS ノード '{name}' 起動 (ROS_DOMAIN_ID={dom})")

    def _spin(self):
        while not self._stop and self.rclpy.ok():
            try:
                self.ex.spin_once(timeout_sec=0.05)
            except Exception:       # noqa: BLE001  終了時の競合
                if self._stop:
                    break

    def now(self):
        return time.monotonic()

    def sub(self, topic, mtype, cb, reliable=False):
        from rclpy.qos import qos_profile_sensor_data, QoSProfile
        qos = QoSProfile(depth=50) if reliable else qos_profile_sensor_data
        return self.node.create_subscription(mtype, topic, cb, qos)

    def pub(self, topic, mtype, depth=10):
        return self.node.create_publisher(mtype, topic, depth)

    def count_publishers(self, topic):
        try:
            return self.node.count_publishers(topic)
        except Exception:       # noqa: BLE001
            return -1

    def get_params(self, node_name, names, timeout=2.0):
        """他ノードのパラメータを取る。取れなければ {}。"""
        try:
            from rcl_interfaces.srv import GetParameters
            cli = self.node.create_client(GetParameters, f"{node_name}/get_parameters")
            if not cli.wait_for_service(timeout_sec=timeout):
                return {}
            req = GetParameters.Request()
            req.names = list(names)
            fut = cli.call_async(req)
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < timeout:
                time.sleep(0.02)
            if not fut.done():
                return {}
            out = {}
            for n, v in zip(names, fut.result().values):
                # type: 2=bool 3=int 4=double 5=string
                val = {1: None, 2: v.bool_value, 3: v.integer_value, 4: v.double_value,
                       5: v.string_value}.get(v.type)
                if val is not None:
                    out[n] = val
            return out
        except Exception:       # noqa: BLE001
            return {}

    def close(self):
        self._stop = True
        try:
            self.th.join(timeout=1.0)
            self.node.destroy_node()
            self.rclpy.try_shutdown()
        except Exception:       # noqa: BLE001
            pass


class Recorder:
    """トピックを受信時刻つきで溜める。extract(msg) -> 数値のタプル。"""

    def __init__(self, ros):
        self.ros = ros
        self.lock = threading.Lock()
        self.data = {}
        self.count = {}
        self.recording = True

    def add(self, name, topic, mtype, extract, reliable=False):
        self.data[name] = []
        self.count[name] = 0

        def cb(msg, n=name):
            t = time.monotonic()
            try:
                v = extract(msg)
            except Exception:       # noqa: BLE001
                return
            with self.lock:
                self.count[n] += 1
                if self.recording:
                    self.data[n].append((t,) + tuple(v))
        self.ros.sub(topic, mtype, cb, reliable=reliable)

    def clear(self, name=None):
        with self.lock:
            for n in ([name] if name else list(self.data)):
                self.data[n] = []

    def array(self, name, t0=None, t1=None):
        with self.lock:
            a = np.array(self.data[name], dtype=float)
        if a.size == 0:
            return a.reshape(0, 1)
        if t0 is not None:
            a = a[a[:, 0] >= t0]
        if t1 is not None:
            a = a[a[:, 0] <= t1]
        return a

    def last(self, name):
        with self.lock:
            return self.data[name][-1] if self.data[name] else None

    def wait(self, names, timeout=5.0):
        """全部の名前に 1 件以上届くまで待つ。届かなかった名前のリストを返す。"""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                miss = [n for n in names if self.count[n] == 0]
            if not miss:
                return []
            time.sleep(0.05)
        return miss

    def rate(self, name, window=2.0):
        a = self.array(name, t0=time.monotonic() - window)
        return len(a) / window if a.size else 0.0


def report_missing(miss, hints=None):
    for n in miss:
        warn(f"{n} が届きません。" + ((hints or {}).get(n, '')))


# =====================================================================
# アクチュエータ
# =====================================================================
class PwmParams:
    """steer_*_us / throttle_*_us / 駆動系定数。bridge が起動中ならその値 (今効いている値) を優先する。"""

    KEYS = ('steer_center_us', 'steer_left_us', 'steer_right_us',
            'throttle_neutral_us', 'throttle_max_us', 'throttle_min_us',
            'tire_diameter_m', 'gear_ratio_total', 'pulses_per_motor_rev')

    def __init__(self, d, source):
        self.steer_center = int(d.get('steer_center_us', 1500))
        self.steer_left = int(d.get('steer_left_us', 1900))
        self.steer_right = int(d.get('steer_right_us', 1100))
        self.thr_neutral = int(d.get('throttle_neutral_us', 1500))
        self.thr_max = int(d.get('throttle_max_us', 1900))
        self.thr_min = int(d.get('throttle_min_us', 1100))
        self.tire_d = float(d.get('tire_diameter_m', 0.060))
        self.gear = float(d.get('gear_ratio_total', 8.27))
        self.ppr = float(d.get('pulses_per_motor_rev', 2.0))
        self.source = source

    @classmethod
    def load(cls, ros=None):
        y = get_yaml_params(HW_PARAMS, 'arduino_bridge')
        if ros is not None:
            live = ros.get_params('/arduino_bridge', cls.KEYS, timeout=1.5)
            if live:
                diff = {k: (y.get(k), live[k]) for k in live
                        if k in y and abs(float(y[k]) - float(live[k])) > 1e-9}
                if diff:
                    warn("起動中の arduino_bridge と hw_params.yaml の値が違います "
                         "(yaml を書き換えた後に bridge を再起動していない?):")
                    for k, (a, b) in diff.items():
                        info(f"    {k}: yaml={a}  bridge={b}")
                y.update(live)
                return cls(y, 'arduino_bridge (起動中の値)')
        return cls(y, 'hw_params.yaml')

    def meters_per_pulse(self):
        return math.pi * self.tire_d / self.gear / self.ppr

    # bridge と同じ写像 (cb_actuator)
    def steer_norm_to_us(self, s):
        s = max(-1.0, min(1.0, s))
        if s >= 0:
            return self.steer_center + s * (self.steer_left - self.steer_center)
        return self.steer_center + (-s) * (self.steer_right - self.steer_center)

    def steer_us_to_norm(self, us):
        """bridge で us にするための steer_norm。届かない us なら (norm, False)。"""
        if us == self.steer_center:
            return 0.0, True
        side = self.steer_left if (us - self.steer_center) * (self.steer_left - self.steer_center) > 0 \
            else self.steer_right
        span = side - self.steer_center
        if span == 0:
            return 0.0, False
        n = (us - self.steer_center) / span
        sgn = 1.0 if side == self.steer_left else -1.0
        ok = 0.0 <= n <= 1.0 + 1e-9
        return sgn * min(1.0, max(0.0, n)), ok

    def thr_norm_to_us(self, t):
        t = max(-1.0, min(1.0, t))
        if t >= 0:
            return self.thr_neutral + t * (self.thr_max - self.thr_neutral)
        return self.thr_neutral + (-t) * (self.thr_min - self.thr_neutral)

    def thr_us_to_norm(self, us):
        if us >= self.thr_neutral:
            span = self.thr_max - self.thr_neutral
            n = (us - self.thr_neutral) / span if span else 0.0
        else:
            span = self.thr_min - self.thr_neutral
            n = -((us - self.thr_neutral) / span) if span else 0.0
        return max(-1.0, min(1.0, n)), abs(n) <= 1.0 + 1e-9


class ActuatorBase:
    """共通: 上限・時間切れ・終了時のニュートラル。

    max_thr_norm: |throttle_norm| の上限 (この値を超える指令は切り詰める)。
    max_time_s: この時間を超えたら自動でニュートラルにして以後の指令を無視する。
    """

    def __init__(self, params, max_thr_norm=0.3, max_time_s=120.0):
        self.p = params
        self.max_thr = float(max_thr_norm)
        self.max_time = float(max_time_s)
        self.t_start = time.monotonic()
        self.steer_us = params.steer_center
        self.thr_us = params.thr_neutral
        self.expired = False
        self.lock = threading.Lock()
        self._closed = False

    def _cap_thr_us(self, us):
        hi = self.p.thr_norm_to_us(self.max_thr)
        lo = self.p.thr_norm_to_us(-self.max_thr)
        a, b = min(lo, hi), max(lo, hi)
        return int(round(min(b, max(a, us))))

    def _check_time(self):
        if not self.expired and time.monotonic() - self.t_start > self.max_time:
            self.expired = True
            print("\n  ★時間の上限に達したのでニュートラルにしました (--max-time で変更)")
        return self.expired

    def set_us(self, steer_us=None, thr_us=None):
        with self.lock:
            if self._check_time():
                steer_us, thr_us = self.p.steer_center, self.p.thr_neutral
            if steer_us is not None:
                self.steer_us = int(round(max(FW_US_MIN, min(FW_US_MAX, steer_us))))
            if thr_us is not None:
                self.thr_us = self._cap_thr_us(thr_us)
        self._apply()

    def set_norm(self, steer=None, thr=None):
        s = None if steer is None else self.p.steer_norm_to_us(steer)
        t = None if thr is None else self.p.thr_norm_to_us(
            max(-self.max_thr, min(self.max_thr, thr)))
        self.set_us(s, t)

    def neutral(self):
        with self.lock:
            self.steer_us = self.p.steer_center
            self.thr_us = self.p.thr_neutral
        self._apply()

    def _apply(self):
        pass

    def close(self):
        if self._closed:
            return
        self._closed = True
        try:
            self.neutral()
            time.sleep(0.4)
            self._disarm()
            print("  ニュートラル・ステア中央を送りました。")
        except Exception as e:      # noqa: BLE001
            warn(f"終了時のニュートラル送信に失敗: {e} (bridge の cmd_timeout と FW の failsafe 300 ms で中立に落ちる)")

    def _disarm(self):
        pass

    # 車輪速 (継承先が実装): 直近 window 秒の平均 [m/s] (符号は bridge と同じく指令の向きで推定)
    def wheel_speed(self, window=0.5):
        return 0.0


class RosActuator(ActuatorBase):
    """/actuator_cmd (DriveCommand) を 20 Hz で送り続ける。bridge は 0.25 s 途絶で中立にする。"""

    def __init__(self, ros, params, **kw):
        super().__init__(params, **kw)
        from minicar_msgs.msg import DriveCommand
        from std_msgs.msg import Float32
        self.ros = ros
        self.DriveCommand = DriveCommand
        n_other = ros.count_publishers('/actuator_cmd')
        self.pub = ros.pub('/actuator_cmd', DriveCommand)
        if n_other > 0:
            warn(f"/actuator_cmd を出しているノードが他に {n_other} 個あります (cmd_arbiter など)。"
                 " 較正は calibration.launch.py (制御を起動しない) で行うこと。")
        self._unreach = set()
        self._ds = []           # (t, ds)
        self._dlock = threading.Lock()
        ros.sub('/sensors/wheel_distance', Float32, self._cb_wheel, reliable=True)
        self.timer = ros.node.create_timer(0.05, self._tick)
        self._disarm_now = False

    def _cb_wheel(self, m):
        with self._dlock:
            self._ds.append((time.monotonic(), float(m.data)))
            if len(self._ds) > 4000:
                self._ds = self._ds[-2000:]

    def wheel_ds(self, t0, t1=None):
        t1 = time.monotonic() if t1 is None else t1
        with self._dlock:
            return float(sum(d for t, d in self._ds if t0 <= t <= t1))

    def wheel_speed(self, window=0.5):
        return self.wheel_ds(time.monotonic() - window) / window

    def _msg(self):
        m = self.DriveCommand()
        m.source = 'calib'
        m.use_raw_throttle = True
        with self.lock:
            s, oks = self.p.steer_us_to_norm(self.steer_us)
            t, okt = self.p.thr_us_to_norm(self.thr_us)
            if not oks and self.steer_us not in self._unreach:
                self._unreach.add(self.steer_us)
                warn(f"ステア {self.steer_us} us は起動中の bridge の範囲 "
                     f"[{self.p.steer_right}, {self.p.steer_left}] の外なので届きません。"
                     " 広げて試すときは --serial (bridge を止めて直結)。")
        m.steer_norm = float(s)
        m.throttle_norm = float(t)
        m.disarm = self._disarm_now
        return m

    def _tick(self):
        if self._check_time():
            with self.lock:
                self.steer_us, self.thr_us = self.p.steer_center, self.p.thr_neutral
        self.pub.publish(self._msg())

    def _apply(self):
        self.pub.publish(self._msg())

    def _disarm(self):
        self._disarm_now = True
        for _ in range(3):
            self.pub.publish(self._msg())
            time.sleep(0.05)
        try:
            self.timer.cancel()
        except Exception:       # noqa: BLE001
            pass


class SerialActuator(ActuatorBase):
    """Arduino に直結する (arduino_bridge は止めておくこと)。プロトコルは arduino_bridge.py と同じ v3.1。"""

    STX, ETX = 0x02, 0x03
    CMD_STEER, CMD_THROTTLE, CMD_ARM, CMD_HEARTBEAT, CMD_PING = 1, 2, 3, 4, 5
    CH_RPM, CH_STATUS, CH_VERSION = 0x14, 0x15, 0x16

    def __init__(self, port, params, baud=115200, **kw):
        super().__init__(params, **kw)
        try:
            import serial
        except ImportError:
            sys.exit("pyserial がありません: sudo apt install python3-serial")
        if bridge_running():
            sys.exit("arduino_bridge が起動中です。--serial は bridge を止めてから "
                     "(または --serial を付けずに ROS 経由で)。")
        self.ser = serial.Serial(port, baud, timeout=0)
        try:
            import termios
            a = termios.tcgetattr(self.ser.fd)
            a[2] &= ~termios.HUPCL
            termios.tcsetattr(self.ser.fd, termios.TCSANOW, a)
        except Exception:       # noqa: BLE001
            pass
        self.buf = bytearray()
        self.rpm = []           # (t, pulses)
        self.status = 0
        self.fw = 0
        self._stop = False
        self._arm = True
        info(f"シリアル {port} を開きました。Nano の再起動待ち (最大 3 秒)...")
        t0 = time.monotonic()
        self._send(self.CMD_PING, 0)
        while time.monotonic() - t0 < 3.0 and self.fw == 0:
            self._read()
            time.sleep(0.05)
            if int((time.monotonic() - t0) * 2) % 2 == 0:
                self._send(self.CMD_PING, 0)
        info(f"FW version: 0x{self.fw:04X}" if self.fw else "★FW の応答がありません (ポート・配線を確認)")
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def _send(self, cmd, v):
        v = int(v) & 0xFFFF
        hi, lo = (v >> 8) & 0xFF, v & 0xFF
        self.ser.write(bytes([self.STX, cmd, hi, lo, self.STX ^ cmd ^ hi ^ lo, self.ETX]))

    def _read(self):
        n = self.ser.in_waiting
        if n:
            self.buf.extend(self.ser.read(n))
        b = self.buf
        while len(b) >= 6:
            if b[0] != self.STX or b[5] != self.ETX or b[4] != (b[0] ^ b[1] ^ b[2] ^ b[3]):
                del b[0]
                continue
            ch, val = b[1], (b[2] << 8) | b[3]
            del b[:6]
            if ch == self.CH_RPM:
                with self.lock:
                    sign = -1.0 if self.thr_us < self.p.thr_neutral - 25 else 1.0
                    self.rpm.append((time.monotonic(), sign * val))
                    if len(self.rpm) > 4000:
                        self.rpm = self.rpm[-2000:]
            elif ch == self.CH_STATUS:
                self.status = val
            elif ch == self.CH_VERSION:
                self.fw = val

    def _loop(self):
        k = 0
        while not self._stop:
            try:
                self._read()
                if self._check_time():
                    with self.lock:
                        self.steer_us, self.thr_us = self.p.steer_center, self.p.thr_neutral
                self._send(self.CMD_ARM, 1 if self._arm else 0) if k % 10 == 0 else None
                with self.lock:
                    s, t = self.steer_us, self.thr_us
                self._send(self.CMD_STEER, s)
                self._send(self.CMD_THROTTLE, t)
                self._send(self.CMD_HEARTBEAT, k & 0xFFFF)
            except Exception as e:      # noqa: BLE001
                warn(f"シリアル: {e}")
            k += 1
            time.sleep(0.05)

    def wheel_pulses(self, t0, t1=None):
        t1 = time.monotonic() if t1 is None else t1
        with self.lock:
            return float(sum(p for t, p in self.rpm if t0 <= t <= t1))

    def wheel_ds(self, t0, t1=None):
        return self.wheel_pulses(t0, t1) * self.p.meters_per_pulse()

    def wheel_speed(self, window=0.5):
        return self.wheel_ds(time.monotonic() - window) / window

    def _disarm(self):
        self._arm = False
        for _ in range(3):
            self._send(self.CMD_STEER, self.p.steer_center)
            self._send(self.CMD_THROTTLE, self.p.thr_neutral)
            self._send(self.CMD_ARM, 0)
            time.sleep(0.05)
        self._stop = True
        try:
            self.th.join(timeout=0.5)
            self.ser.close()
        except Exception:       # noqa: BLE001
            pass


def bridge_running():
    try:
        out = subprocess.run(['pgrep', '-f', 'arduino_bridge'], capture_output=True, text=True).stdout
        mine = str(os.getpid())
        return any(p and p != mine for p in out.split())
    except Exception:       # noqa: BLE001
        return False


def add_actuator_args(ap, max_thr=0.3, max_time=120.0):
    ap.add_argument('--serial', nargs='?', const='auto', default=None,
                    help='arduino_bridge を止めて Arduino に直結する (ポートを省くと A1M8 以外の USB シリアル)')
    ap.add_argument('--max-throttle', type=float, default=max_thr,
                    help=f'|throttle_norm| の上限 (既定 {max_thr})')
    ap.add_argument('--max-time', type=float, default=max_time,
                    help=f'動かす時間の上限 [s] (既定 {max_time:.0f})。超えたら自動でニュートラル')


def make_actuator(args, ros=None):
    if args.serial:
        p = PwmParams.load(None)
        info(f"PWM 設定: {p.source}")
        from minicar_common.serial_ports import nano_port
        return SerialActuator(nano_port(args.serial), p, max_thr_norm=args.max_throttle, max_time_s=args.max_time)
    p = PwmParams.load(ros)
    info(f"PWM 設定: {p.source}")
    return RosActuator(ros, p, max_thr_norm=args.max_throttle, max_time_s=args.max_time)


# =====================================================================
# キー入力 (steer_calib の対話用)
# =====================================================================
class RawKeys:
    """with RawKeys() as k: c = k.get(timeout) — 1 文字ずつ読む (Enter 不要)。"""

    def __enter__(self):
        import termios
        import tty
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def get(self, timeout=0.1):
        import select
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        if r:
            return sys.stdin.read(1)
        return None

    def __exit__(self, *a):
        import termios
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


def enter_pressed():
    """Enter が押されたか (ブロックしない)。"""
    import select
    r, _, _ = select.select([sys.stdin], [], [], 0)
    if r:
        sys.stdin.readline()
        return True
    return False
