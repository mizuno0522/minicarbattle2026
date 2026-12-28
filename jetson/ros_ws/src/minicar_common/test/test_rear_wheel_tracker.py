"""後輪の帯を数える推定の試験 (ROS なし): python3 -m pytest minicar_common/test/test_rear_wheel_tracker.py"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from minicar_common.rear_wheel_tracker import RearWheelTracker, WheelStopGuard  # noqa: E402
from minicar_common.wheel_speed_model import ThrottleSpeedModel  # noqa: E402

D = math.pi * 0.0572 / 6


class Bands:
    """後輪。±15% のむらのある 6 本の帯の前を転がった距離から本数を返す"""
    def __init__(self, seed=1):
        r = random.Random(seed)
        w = [1 + r.uniform(-0.15, 0.15) for _ in range(6)]
        self.edges = [sum(w[:i + 1]) / sum(w) * 6 * D for i in range(6)]
        self.s = r.uniform(0, 6 * D)

    def _count(self):
        turns, rest = divmod(self.s, 6 * D)
        return int(turns) * 6 + sum(rest >= e for e in self.edges)

    def roll(self, ds):
        n0 = self._count()
        self.s += ds
        return abs(self._count() - n0)


def run(profile, gain=1.0, seed=1, stop_at=None, dead_at=None, use_guard=False):
    """profile: [(秒, スロットルの指令)]。stop_at: この時刻に壁で止まる (前輪は空転)、dead_at: センサが止まる
    戻り値 (推定器, 番人, [(t, 真の速さ, 推定の速さ, 真の距離, 推定の距離, 出したスロットル, 番人の状態)])"""
    real = ThrottleSpeedModel(kind='esc')
    wheel, tr, g = Bands(seed), RearWheelTracker(D), WheelStopGuard()
    t = x = est = 0.0
    out, log = 0.0, []
    for dur, cmd in profile:
        for _ in range(int(round(dur / 0.05))):
            thr = out if use_guard and g.state != g.OK else cmd
            v = gain * real.step(thr, 0.0, 0.05)
            if stop_at is not None and t >= stop_at:
                v = 0.0
            x += v * 0.05
            n = wheel.roll(v * 0.05)
            if dead_at is not None and t >= dead_at:
                n = 0
            est += tr.step(n, thr, 0.0, 0.05)
            out = g.step(n, cmd, tr, 0.05)
            t += 0.05
            log.append((t, v, tr.v, x, est, thr, g.state))
    return tr, g, log


def test_distance_and_speed():
    """加速・ブレーキ・低速・惰行。車の出足が変わっても距離は本数に従い、速さは 0.15 秒前の本当の速さに合い、止まれば 0"""
    for gain in (0.7, 1.0, 1.3):
        for seed in range(5):
            _, g, log = run([(2, 0), (5, 0.35), (1.0, -0.4), (4, 0.2), (3, 0.38), (6, 0)], gain, seed)
            assert abs(log[-1][3] - log[-1][4]) < 0.05, (gain, seed, log[-1])
            late = [(b[2] - a[1]) ** 2 for a, b in zip(log, log[3:]) if 3.5 <= b[0] <= 15]
            assert math.sqrt(sum(late) / len(late)) < 0.15, (gain, seed)
            assert log[-1][2] == 0.0 and g.state == g.OK


def test_speed_drops_to_zero_when_the_wheel_stops():
    """急に止まったら、速さは 0.1 秒で 0.3 m/s 以下、0.3 秒で 0"""
    tr = RearWheelTracker(D)
    for _ in range(40):
        tr.step(5, 0.3, 0.0, 0.05)
    assert abs(tr.v - 3.0) < 0.05
    v = [abs(tr.step(0, 0.3, 0.0, 0.05)) or tr.v for _ in range(6)]
    assert v[1] <= 0.31 and v[5] == 0.0, v


def test_brake_is_not_reverse():
    _, _, log = run([(4, 0.35), (0.6, -0.6)])
    assert min(a[2] for a in log) >= 0.0
    assert abs(log[-1][3] - log[-1][4]) < 0.08


def test_reverse_after_stop():
    tr, _, _ = run([(3, 0.25), (6, 0.0)])
    wheel, x, true = Bands(), 0.0, 0.0
    for i in range(80):                                   # FW の手順 (約 1.35 秒) のあと 0.3 m/s で下がる
        ds = 0.3 * 0.05 if i >= 27 else 0.0
        true += ds
        x += tr.step(wheel.roll(-ds), -0.3, 0.0, 0.05)
    assert tr.direction == -1 and tr.v < -0.1
    assert abs(x + true) < 0.08, (x, true)
    for _ in range(12):
        tr.step(0, 0.2, 0.0, 0.05)
    assert tr.direction == 1


def test_circles_match_the_centre():
    """左回り・右回りの円。車輪の位置を座標で動かして本数を作り、左右どちらの後輪でも中心の道のりに合う (差 2% 以内)。
    横位置の符号を取り違えると、合わないことも確かめる"""
    def ratio(y_true, y_set, sign):
        wheel, tr = Bands(), RearWheelTracker(D, y_set)
        v, R = 1.5, 1.0
        wz, th, centre, est, p = sign * v / R, 0.0, 0.0, 0.0, None
        for i in range(400):
            th += wz * 0.05
            c = (sign * R * math.sin(th), -sign * R * math.cos(th))        # 向き th で進む円
            w = (c[0] - y_true * math.sin(th), c[1] + y_true * math.cos(th))
            if p is not None:
                ds = 2 * R * math.sin(abs(wz) * 0.025)
                r = math.hypot(w[0] - p[0], w[1] - p[1])
                d = tr.step(wheel.roll(r), 0.2, wz, 0.05)
                if i > 40:
                    centre += ds
                    est += d
            p = w
        return est / centre
    for y in (-0.07, 0.07):
        for sign in (1, -1):
            assert abs(ratio(y, y, sign) - 1) < 0.02, (y, sign, ratio(y, y, sign))
            assert abs(ratio(y, -y, sign) - 1) > 0.10


def test_wall_stops_the_wheel_position_does_not_run_away():
    """前輪だけ空転: 位置は進まず、アクセルが切れる"""
    for thr, limit in ((0.35, 0.45), (0.12, 1.15)):
        _, _, log = run([(8, thr)], stop_at=4.0, use_guard=True)
        assert abs(log[-1][4] - log[-1][3]) < 0.06, (thr, log[-1])
        cut = next(a[0] for a in log if a[6] == 'cut')
        assert cut - 4.0 <= limit, (thr, cut)
        assert max(a[5] for a in log if a[0] > cut + 0.06) <= 0.0


def test_dead_sensor_cuts_throttle_then_gives_up():
    """走行中にセンサが止まる → 切れる → 脱出の後退でも 0 本 → 走行をやめ、そのまま戻らない"""
    _, g, log = run([(6, 0.35), (4, -0.3), (3, 0.3)], dead_at=4.0, use_guard=True)
    assert g.state == g.FAULT
    assert max(a[5] for a in log if a[0] > 4.5) <= 0.0
    assert all(a[5] == 0.0 for a in log if a[0] > 9.0)
    _, g, log = run([(6, 0.14)], dead_at=4.0, use_guard=True)         # 1 m/s 前後
    assert next(a[0] for a in log if a[6] == 'cut') - 4.0 <= 1.15


def test_recovery_that_moves_clears_the_cut():
    tr, g, _ = run([(6, 0.35)], stop_at=4.0, use_guard=True)
    assert g.state == g.CUT
    wheel = Bands()
    for i in range(80):
        n = wheel.roll(-0.3 * 0.05 if i > 28 else 0.0)
        tr.step(n, -0.3, 0.0, 0.05)
        g.step(n, -0.3, tr, 0.05)
    assert g.state == g.OK
    for i in range(10):
        out = g.step(1, 0.2, tr, 0.05)
    assert out == 0.2


def test_cut_never_becomes_reverse_drive():
    """アクセルを切るときのブレーキは、Nano が後退へ移る前に終わる。後退中に切るときは中立"""
    tr, _, log = run([(6, 0.35)], stop_at=4.0, use_guard=True)
    assert not tr.in_reverse
    brake = [a[0] for a in log if a[5] < 0.0]
    assert 0.9 < brake[-1] - brake[0] < 1.15
    tr, g, wheel = RearWheelTracker(D), WheelStopGuard(), Bands()
    out = []
    for i in range(80):                                   # 後退で走っている途中で動けなくなる
        n = wheel.roll(-0.3 * 0.05 if 28 < i < 55 else 0.0)
        tr.step(n, out[-1] if out and g.state != g.OK else -0.3, 0.0, 0.05)
        out.append(g.step(n, -0.3, tr, 0.05))
        if g.state == g.CUT:
            assert tr.in_reverse and out[-1] == 0.0
    assert g.state == g.CUT


def test_noise_burst_is_clipped():
    tr = RearWheelTracker(D)
    assert tr.step(400, 0.3, 0.0, 0.05) < 0.5
    assert tr.dropped > 380
