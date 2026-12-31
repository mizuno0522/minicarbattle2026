"""ROS 2 が無い PC (Mac など) で、本番のノードをそのまま動かすための代用品。

rclpy・メッセージ・launch・py_trees のうち、うちのノードが使っている機能だけを 1 プロセスの中で真似る。
時計は計算上の時刻で、イベントを時刻の順に 1 件ずつ処理する。PC の重さで結果は変わらない。
メッセージとパラメータの型は rclpy (Humble) と同じ厳しさで調べる (int を float の欄へ入れると止まる)。

真似ていないもの: DDS の取りこぼし・QoS の不一致・計算の重さによる遅れ (COST に書いた分だけ遅らせる)・カメラ・Unity。
"""
import array
import collections
import copy
import ctypes
import enum
import glob
import heapq
import os
import random
import re
import sys
import types

import numpy as np

T0_NS = 1_767_100_000_000_000_000
ARR = dict(float32='f', float64='d', int8='b', uint8='B', int16='h', uint16='H', int32='i', uint32='I', int64='q', uint64='Q')
INTS = {k for k in ARR if 'int' in k} | {'byte', 'char'}

STD = {
    'builtin_interfaces/Time': 'int32 sec\nuint32 nanosec',
    'std_msgs/Header': 'builtin_interfaces/Time stamp\nstring frame_id',
    **{f'std_msgs/{n}': f'{t} data' for n, t in dict(Bool='bool', String='string', Float32='float32', Float64='float64', Int8='int8',
       UInt8='uint8', Int32='int32', UInt32='uint32', Float32MultiArray='float32[]', Float64MultiArray='float64[]').items()},
    'rcl_interfaces/SetParametersResult': 'bool successful\nstring reason',
    'std_msgs/ColorRGBA': 'float32 r\nfloat32 g\nfloat32 b\nfloat32 a',
    'geometry_msgs/Point': 'float64 x\nfloat64 y\nfloat64 z',
    'geometry_msgs/Vector3': 'float64 x\nfloat64 y\nfloat64 z',
    'geometry_msgs/Quaternion': 'float64 x\nfloat64 y\nfloat64 z\nfloat64 w 1.0',
    'geometry_msgs/Pose': 'geometry_msgs/Point position\ngeometry_msgs/Quaternion orientation',
    'geometry_msgs/PoseStamped': 'std_msgs/Header header\ngeometry_msgs/Pose pose',
    'geometry_msgs/PoseWithCovariance': 'geometry_msgs/Pose pose\nfloat64[36] covariance',
    'geometry_msgs/Twist': 'geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular',
    'geometry_msgs/TwistWithCovariance': 'geometry_msgs/Twist twist\nfloat64[36] covariance',
    'geometry_msgs/Transform': 'geometry_msgs/Vector3 translation\ngeometry_msgs/Quaternion rotation',
    'geometry_msgs/TransformStamped': 'std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/Transform transform',
    'nav_msgs/Odometry': 'std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/PoseWithCovariance pose\ngeometry_msgs/TwistWithCovariance twist',
    'nav_msgs/Path': 'std_msgs/Header header\ngeometry_msgs/PoseStamped[] poses',
    'nav_msgs/MapMetaData': 'builtin_interfaces/Time map_load_time\nfloat32 resolution\nuint32 width\nuint32 height\ngeometry_msgs/Pose origin',
    'nav_msgs/OccupancyGrid': 'std_msgs/Header header\nnav_msgs/MapMetaData info\nint8[] data',
    'sensor_msgs/LaserScan': 'std_msgs/Header header\nfloat32 angle_min\nfloat32 angle_max\nfloat32 angle_increment\nfloat32 time_increment\n'
                             'float32 scan_time\nfloat32 range_min\nfloat32 range_max\nfloat32[] ranges\nfloat32[] intensities',
    'sensor_msgs/Range': 'uint8 ULTRASOUND=0\nuint8 INFRARED=1\nstd_msgs/Header header\nuint8 radiation_type\nfloat32 field_of_view\n'
                         'float32 min_range\nfloat32 max_range\nfloat32 range',
    'sensor_msgs/Imu': 'std_msgs/Header header\ngeometry_msgs/Quaternion orientation\nfloat64[9] orientation_covariance\n'
                       'geometry_msgs/Vector3 angular_velocity\nfloat64[9] angular_velocity_covariance\n'
                       'geometry_msgs/Vector3 linear_acceleration\nfloat64[9] linear_acceleration_covariance',
    'sensor_msgs/MagneticField': 'std_msgs/Header header\ngeometry_msgs/Vector3 magnetic_field\nfloat64[9] magnetic_field_covariance',
    'sensor_msgs/Temperature': 'std_msgs/Header header\nfloat64 temperature\nfloat64 variance',
    'sensor_msgs/Image': 'std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\nuint32 step\nuint8[] data',
    'sensor_msgs/CompressedImage': 'std_msgs/Header header\nstring format\nuint8[] data',
    'sensor_msgs/CameraInfo': 'std_msgs/Header header\nuint32 height\nuint32 width',
    'visualization_msgs/Marker': 'std_msgs/Header header', 'visualization_msgs/MarkerArray': 'visualization_msgs/Marker[] markers',
}
MSG = {}


class Msg:
    _f = {}

    def __init__(self, **kw):
        d = self.__dict__
        for k, (t, seq, dv) in self._f.items():
            d[k] = dv if seq is None and t not in MSG else MSG[t]() if seq is None else (
                np.zeros(seq) if seq else array.array(ARR[t]) if t in ARR else [])
        for k, v in kw.items():
            setattr(self, k, v)

    def __setattr__(self, k, v):
        spec = self._f.get(k)
        if spec is None:
            raise AttributeError(f'{type(self).__name__} に {k} という欄は無い')
        t, seq, _ = spec
        if seq is None:
            ok = (isinstance(v, MSG[t]) if t in MSG else isinstance(v, bool) if t == 'bool' else isinstance(v, str) if t == 'string'
                  else isinstance(v, int) if t in INTS else isinstance(v, float))
            if ok and t == 'float32':
                v = ctypes.c_float(v).value
            elif ok and t in INTS:
                array.array(ARR.get(t, 'B'), [v])          # 範囲の外なら OverflowError
        elif seq:
            ok = len(v) == seq
        elif isinstance(v, array.array):
            ok = v.typecode == ARR.get(t)
        else:
            want = MSG.get(t) or (float if t.startswith('float') else str if t == 'string' else bool if t == 'bool' else int)
            ok = isinstance(v, (list, tuple, set, bytes, bytearray)) and all(isinstance(q, want) for q in v)
            if ok and t in ARR:
                v = array.array(ARR[t], v)
        if not ok:
            raise AssertionError(f'{type(self).__name__}.{k} は {t}{"" if seq is None else "[]"} だが {type(v).__name__} を入れた')
        self.__dict__[k] = v

    def _copy(self):
        o = object.__new__(type(self))
        for k, v in self.__dict__.items():
            o.__dict__[k] = (v._copy() if isinstance(v, Msg) else v if isinstance(v, (int, float, str)) else
                             [q._copy() if isinstance(q, Msg) else q for q in v] if isinstance(v, (list, tuple)) else copy.copy(v))
        return o


def _mod(name, **kw):
    m = types.ModuleType(name)
    m.__dict__.update(kw)
    m.__path__ = []
    sys.modules[name] = m
    if '.' in name:
        p, c = name.rsplit('.', 1)
        if p in sys.modules:
            setattr(sys.modules[p], c, m)
    return m


def _define(full, text):
    pkg, name = full.split('/')
    fields, const = {}, {}
    for line in text.splitlines():
        line = line.split('#')[0].strip()
        if not line:
            continue
        c = re.match(r'(\w+)\s+(\w+)\s*=\s*(.+)$', line)
        if c:
            const[c[2]] = float(c[3]) if 'float' in c[1] else c[3].strip('"\'') if c[1] == 'string' else int(c[3])
            continue
        p = line.split(None, 2)
        a = re.match(r'([\w/]+)(?:\[(\d*)\])?$', p[0])
        t = a[1] if '/' in a[1] or a[1] in ARR or a[1] in ('bool', 'string', 'byte', 'char') else f'{pkg}/{a[1]}'
        dv = '' if t == 'string' else False if t == 'bool' else 0.0 if 'float' in t else 0
        if len(p) > 2:
            dv = type(dv)(p[2]) if t != 'bool' else p[2].lower() == 'true'
        fields[p[1]] = (t, None if a[2] is None else int(a[2] or 0), dv)
    MSG[full] = type(name, (Msg,), {'_f': fields, **const})


# ---------------------------------------------------------------- 時計・イベント・通信
class World:
    COST = {'mppi_controller': 0.013, 'sensor_fusion': 0.008}      # タイマー 1 回の計算時間 [s] (Jetson での目安)

    def __init__(self, seed=0):
        self.t, self.q, self.n = 0, [], 0
        self.rng = random.Random(seed)
        self.subs, self.latched, self.log, self.topics = {}, {}, [], set()
        self.nodes, self.busy = {}, {}
        self.spec = None
        k = float(os.environ.get('NOROS_COST', '1'))              # 計算時間の倍率 (Jetson が重い時の確認)
        self.COST = {n: c * k for n, c in self.COST.items()}

    def at(self, ns, fn):
        self.n += 1
        heapq.heappush(self.q, (int(ns), self.n, fn))

    def run_until(self, sec):
        end = int(sec * 1e9)
        while self.q and self.q[0][0] <= end:
            t, _, fn = heapq.heappop(self.q)
            self.t = max(self.t, t)
            fn()
        self.t = end


W = World()


class Time:
    def __init__(self, seconds=0, nanoseconds=0, clock_type=None):
        self.nanoseconds = int(seconds * 1e9) + int(nanoseconds)

    def to_msg(self):
        return MSG['builtin_interfaces/Time'](sec=self.nanoseconds // 10**9, nanosec=self.nanoseconds % 10**9)

    @staticmethod
    def from_msg(m, clock_type=None):
        return Time(nanoseconds=m.sec * 10**9 + m.nanosec)

    def __sub__(self, o):
        return Duration(nanoseconds=self.nanoseconds - o.nanoseconds) if isinstance(o, Time) else Time(nanoseconds=self.nanoseconds - o.nanoseconds)

    def __add__(self, o):
        return Time(nanoseconds=self.nanoseconds + o.nanoseconds)

    def __lt__(self, o):
        return self.nanoseconds < o.nanoseconds


class Duration:
    def __init__(self, seconds=0, nanoseconds=0):
        self.nanoseconds = int(seconds * 1e9) + int(nanoseconds)


class Timer:
    def __init__(self, node, period, cb):
        self.node, self.p, self.cb, self.gen, self.wait = node, int(period * 1e9), cb, 0, False
        self._arm(W.t + self.p)

    def _arm(self, t):
        g = self.gen
        W.at(t, lambda: self._fire(g, t))

    def _fire(self, g, t):
        if g != self.gen:
            return
        self._arm(t + self.p)
        if not self.wait:                                  # 前の分がまだ待っていれば 1 回にまとめる (rclpy と同じ)
            self.wait = True
            self.node._call(self._run)

    def _run(self):
        self.wait = False
        self.cb()

    def cancel(self):
        self.gen += 1

    def reset(self):
        self.gen += 1
        self._arm(W.t + self.p)


class Logger:
    def __init__(self, name):
        self.name, self.last = name, {}

    def _w(self, lv, m, throttle_duration_sec=0.0, once=False, skip_first=False):
        k = sys._getframe(2).f_lineno
        if k in self.last and (once or W.t - self.last[k] < throttle_duration_sec * 1e9):
            return
        self.last[k] = W.t
        W.log.append((W.t / 1e9, lv, self.name, str(m)))

    def debug(self, m, **k): pass
    def info(self, m, **k): self._w('I', m, **k)
    def warn(self, m, **k): self._w('W', m, **k)
    def error(self, m, **k): self._w('E', m, **k)
    def fatal(self, m, **k): self._w('F', m, **k)
    warning = warn


class QoSProfile:
    def __init__(self, depth=10, reliability=None, history=None, durability=None, **k):
        self.depth, self.durability = depth, durability


class Pol(enum.Enum):
    RELIABLE = 1; BEST_EFFORT = 2; KEEP_LAST = 3; KEEP_ALL = 4; TRANSIENT_LOCAL = 5; VOLATILE = 6
    RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL = 5; RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT = 2


class Publisher:
    def __init__(self, node, typ, topic, qos):
        self.node, self.typ, self.topic = node, typ, topic
        self.latch = getattr(qos, 'durability', None) == Pol.TRANSIENT_LOCAL
        W.topics.add(topic)

    def get_subscription_count(self):
        return len(W.subs.get(self.topic, []))

    def publish(self, m):
        if not isinstance(m, self.typ):
            raise TypeError(f'{self.topic}: {self.typ.__name__} の所へ {type(m).__name__}')
        m = m._copy()
        if self.latch:
            W.latched.setdefault(self.topic, {})[id(self)] = m
        for s in W.subs.get(self.topic, []):
            if s.typ is not self.typ:
                raise TypeError(f'{self.topic}: 送り手 {self.typ.__name__}・受け手 {s.typ.__name__} ({s.node.name})')
            s._post(m, W.t + self.node._cost_ns + int(W.rng.uniform(2e5, 1.5e6)))


class Subscription:
    def __init__(self, node, typ, topic, cb, qos):
        self.node, self.typ, self.topic, self.cb, self.last = node, typ, topic, cb, 0
        self.queue, self.wait = collections.deque(maxlen=qos if isinstance(qos, int) else getattr(qos, 'depth', 10)), False
        W.subs.setdefault(topic, []).append(self)
        if getattr(qos, 'durability', None) == Pol.TRANSIENT_LOCAL:
            for m in W.latched.get(topic, {}).values():
                self._post(m, W.t + 10**6)

    def _post(self, m, t):
        self.last = t = max(t, self.last + 1)              # 同じ購読の中で順番は入れ替わらない
        W.at(t, lambda: self._arrive(m))

    def _arrive(self, m):
        self.queue.append(m)                               # 深さを超えた古い分は捨てる
        if len(self.queue) == 1 or not self.wait:
            self.wait = True
            self.node._call(self._take, cost=False)

    def _take(self):
        self.wait = False
        if not self.queue:
            return
        m = self.queue.popleft()
        if self.queue:
            self.wait = True
            W.at(W.t, lambda: self.node._call(self._take, cost=False))
        if self.cb:
            self.cb(m)


class Param:
    def __init__(self, name, value):
        self.name, self.value = name, value


def _ptype(v):
    if isinstance(v, (list, tuple)):
        return ('[]', type(v[0]) if len(v) else None)
    return type(v)


class Node:
    def __init__(self, name, **k):
        sp = W.spec or {}
        self.name = sp.get('name') or name
        self._ov, self._remap, self._p, self._cb = sp.get('params', {}), sp.get('remap', {}), {}, []
        self._log, self._cost_ns = Logger(self.name), 0
        self.undeclared = lambda: sorted(set(self._ov) - set(self._p))
        W.nodes[self.name] = self

    def _call(self, cb, *a, cost=True):
        c = int(W.COST.get(self.name, 0.0005 if cost else 0.0) * 1e9) if cost else 0
        busy = W.busy.get(self.name, 0)
        if W.t < busy:                                     # 前の計算が終わるまで待つ (1 ノード = 1 スレッド)
            W.at(busy, lambda: self._call(cb, *a, cost=cost))
            return
        W.busy[self.name] = W.t + c
        self._cost_ns = c
        cb(*a)
        self._cost_ns = 0

    def declare_parameter(self, n, v=None, *a, **k):
        o = self._ov.get(n, v)
        if v is not None and n in self._ov:
            a, b = _ptype(v), _ptype(o)
            if a != b and not (isinstance(a, tuple) and isinstance(b, tuple) and None in (a[1], b[1])):
                raise TypeError(f'{self.name} の {n}: {a} と宣言した所へ {b} ({o!r})。rclpy では起動時に止まる')
        self._p[n] = o
        return Param(n, o)

    def get_parameter(self, n): return Param(n, self._p[n])
    def add_on_set_parameters_callback(self, f): self._cb.append(f)

    def _topic(self, t):
        t = t if t.startswith('/') else ('/' + self.name + t[1:] if t.startswith('~') else '/' + t)
        return self._remap.get(t, t)

    def create_publisher(self, typ, topic, qos, **k): return Publisher(self, typ, self._topic(topic), qos)
    def create_subscription(self, typ, topic, cb, qos, **k): return Subscription(self, typ, self._topic(topic), cb, qos)
    def create_timer(self, p, cb, **k): return Timer(self, p, cb)
    def destroy_timer(self, t): t.cancel()

    def destroy_subscription(self, s):
        s.cb = None
        W.subs[s.topic] = [q for q in W.subs[s.topic] if q is not s]

    def get_clock(self): return types.SimpleNamespace(now=lambda: Time(nanoseconds=T0_NS + W.t), clock_type=None)
    def get_logger(self): return self._log
    def get_name(self): return self.name
    def get_namespace(self): return '/'
    def destroy_node(self): pass


# ---------------------------------------------------------------- py_trees (memory=False の並びと選択だけ)
class Status(enum.Enum):
    SUCCESS = 'SUCCESS'; FAILURE = 'FAILURE'; RUNNING = 'RUNNING'; INVALID = 'INVALID'


class Behaviour:
    def __init__(self, name=''):
        self.name, self.status, self.children, self.parent, self.feedback_message = name, Status.INVALID, [], None, ''
        self.logger = types.SimpleNamespace(debug=lambda *a: None, info=lambda *a: None, warning=lambda *a: None)

    def setup(self, **k): pass
    def initialise(self): pass
    def terminate(self, s): pass
    def update(self): return Status.INVALID

    def tick(self):
        if self.status != Status.RUNNING:
            self.initialise()
        s = self.update()
        if s != Status.RUNNING:
            self.stop(s)
        self.status = s

    def stop(self, s=Status.INVALID):
        self.terminate(s)
        self.status = s

    def iterate(self):
        for c in self.children:
            yield from c.iterate()
        yield self

    def tip(self):
        return self if self.status != Status.INVALID else None


class Composite(Behaviour):
    def __init__(self, name='', memory=False, children=None):
        super().__init__(name)
        assert not memory, 'memory=True は真似ていない'
        self.current_child = None
        self.add_children(children or [])

    def add_child(self, c): self.children.append(c); c.parent = self; return c.name
    def add_children(self, cs): [self.add_child(c) for c in cs]; return self

    def stop(self, s=Status.INVALID):
        if s == Status.INVALID:
            self.current_child = None
            for c in self.children:
                if c.status != Status.INVALID:
                    c.stop(s)
        self.terminate(s)
        self.status = s

    def tip(self):
        return self.current_child.tip() if self.current_child is not None else super().tip()


class Sequence(Composite):
    def tick(self):
        if self.status != Status.RUNNING:
            for c in self.children:
                if c.status != Status.INVALID:
                    c.stop()
            self.initialise()
        for i, c in enumerate(self.children):
            self.current_child = c
            c.tick()
            if c.status != Status.SUCCESS:
                self.status = c.status
                for d in self.children[i + 1:]:
                    if d.status != Status.INVALID:
                        d.stop()
                return
        self.stop(Status.SUCCESS)


class Selector(Composite):
    def tick(self):
        if self.status != Status.RUNNING:
            self.initialise()
        prev = self.current_child
        for i, c in enumerate(self.children):
            c.tick()
            if c.status in (Status.RUNNING, Status.SUCCESS):
                self.current_child, self.status = c, c.status
                if prev is not c:
                    for d in self.children[i + 1:]:
                        if d.status != Status.INVALID:
                            d.stop()
                return
        self.status = Status.FAILURE
        self.current_child = self.children[-1] if self.children else None


class Inverter(Behaviour):
    def __init__(self, name='', child=None):
        super().__init__(name)
        self.children, self.decorated = [child], child
        child.parent = self

    def tick(self):
        if self.status != Status.RUNNING:
            self.initialise()
        self.decorated.tick()
        s = {Status.SUCCESS: Status.FAILURE, Status.FAILURE: Status.SUCCESS}.get(self.decorated.status, self.decorated.status)
        if s != Status.RUNNING:
            self.terminate(s)
        self.status = s

    def stop(self, s=Status.INVALID):
        self.terminate(s)
        if s == Status.INVALID and self.decorated.status != Status.INVALID:
            self.decorated.stop(s)
        self.status = s

    def tip(self):
        return self.decorated.tip() if self.decorated.status != Status.INVALID else super().tip()


class BehaviourTree:
    def __init__(self, root): self.root, self.count = root, 0
    def setup(self, **k): pass

    def tick(self, *a, **k):
        self.root.tick()
        self.count += 1


# ---------------------------------------------------------------- 差し込み
class Spun(BaseException):
    """rclpy.spin まで来た = ノードができた。main() から抜けるために投げる"""


def _spin(node, executor=None):
    raise Spun


def install(src, prefix):
    """sys.modules へ代用品を入れる。src は ros_ws/src、prefix は install の代わりの置き場 (無ければ作る)"""
    for full, text in STD.items():
        _define(full, text)
    for f in sorted(glob.glob(f'{src}/minicar_msgs/msg/*.msg')):
        _define('minicar_msgs/' + os.path.basename(f)[:-4], open(f, encoding='utf-8').read())
    pk = {}
    for full, c in MSG.items():
        p, n = full.split('/')
        pk.setdefault(p, {})[n] = c
    for p, cs in pk.items():
        _mod(p)
        _mod(p + '.msg', **cs)
    _mod('rclpy', init=lambda *a, **k: None, shutdown=lambda *a, **k: None, try_shutdown=lambda *a, **k: None, ok=lambda *a, **k: True,
         spin=_spin, create_node=lambda n, **k: Node(n))
    _mod('rclpy.node', Node=Node)
    _mod('rclpy.time', Time=Time)
    _mod('rclpy.duration', Duration=Duration)
    _mod('rclpy.executors', ExternalShutdownException=type('ExternalShutdownException', (Exception,), {}))
    _mod('rclpy.qos', QoSProfile=QoSProfile, qos_profile_sensor_data=QoSProfile(),
         **{k: Pol for k in ('QoSReliabilityPolicy', 'QoSHistoryPolicy', 'QoSDurabilityPolicy', 'ReliabilityPolicy', 'HistoryPolicy', 'DurabilityPolicy')})
    _mod('tf2_ros', TransformBroadcaster=lambda n: types.SimpleNamespace(sendTransform=lambda t: None))
    _mod('cv_bridge', CvBridge=object)
    for pkg in os.listdir(src):
        d = f'{prefix}/lib/{pkg}'
        if os.path.isdir(f'{src}/{pkg}/scripts') and not os.path.lexists(d):
            os.makedirs(f'{prefix}/lib', exist_ok=True)
            os.symlink(f'{src}/{pkg}/scripts', d)
    _mod('ament_index_python')
    _mod('ament_index_python.packages', get_package_share_directory=lambda n: f'{src}/{n}', get_package_prefix=lambda n: prefix)
    _mod('py_trees')
    _mod('py_trees.common', Status=Status)
    _mod('py_trees.behaviour', Behaviour=Behaviour)
    _mod('py_trees.composites', Selector=Selector, Sequence=Sequence)
    _mod('py_trees.decorators', Inverter=Inverter)
    _mod('py_trees.trees', BehaviourTree=BehaviourTree)
    _mod('py_trees.display', unicode_tree=lambda *a, **k: '')
    sys.path.insert(0, f'{src}/minicar_common')
    import minicar_common
    minicar_common.rclpy_lean = _mod('minicar_common.rclpy_lean')


def patch_time():
    """time.* を計算上の時刻にする (ノードの中の時間切れの判定が、計算上の時刻で働くように)"""
    import time
    time.real_perf = time.perf_counter
    time.time = lambda: (T0_NS + W.t) / 1e9
    time.monotonic = time.perf_counter = lambda: 1000.0 + W.t / 1e9
    time.monotonic_ns = time.perf_counter_ns = lambda: 10**12 + W.t
    time.sleep = lambda s: None
