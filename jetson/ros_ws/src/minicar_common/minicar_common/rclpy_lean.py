"""
rclpy の購読・配信で、既定の QoS イベント (QoS の不一致の通知) を作らない。

読み込むだけで効く (import minicar_common.rclpy_lean)。rclpy (Humble) は購読・配信のたびに
「QoS の不一致」の通知を受けるイベントを 1 つずつ作り、起こされるたびに全部を待ちの集合 (wait set) へ
並べ直す。うちのノードは購読が多く (BT は 23 本)、20〜50 Hz のトピックで毎秒数百回起こされるので、
この並べ直しが自前の処理より重かった (2026-09-28、py-spy: 全ノードで自前の処理 14%、rclpy の待ち・
取り出し 78%)。イベントを作らないと、1 台構成の sim で全ノードの CPU が 17% 減った
(BT 46 → 31%、sim 39 → 29%)。
失うのは「QoS が合わない相手がいる」という警告のログだけ (通信そのものは変わらない)。
呼び出し側が event_callbacks を渡したときは、そちらを使う。

✎ 2026-12-27: rclpy.spin も軽いループに差し替える。標準の spin は起こされるたびに、待ちの集合を作り直し、
コルーチンとタスクを 1 件ずつ作る。cProfile では cmd_arbiter の時間の 9 割がこれだった。
ここのループは待ちの集合を使い回し、コールバックを直接呼ぶ。呼ぶ順 (タイマー → 購読 → サービス) と、
1 回の待ちで購読ごとに 1 件ずつ取り出すことは標準と同じ。
次のときは標準の spin をそのまま使う: executor を渡された・クライアントや waitable や自前の guard を持つノード・
環境変数 MINICAR_LEAN_SPIN=0 (元に戻すスイッチ)。async のコールバックには対応しない (うちには無い)。
"""
import inspect
import os

import rclpy
import rclpy.node as _node
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.qos_event import PublisherEventCallbacks, SubscriptionEventCallbacks

_create_subscription = _node.Node.create_subscription
_create_publisher = _node.Node.create_publisher


def _lean_create_subscription(self, *args, **kwargs):
    kwargs.setdefault('event_callbacks', SubscriptionEventCallbacks(use_default_callbacks=False))
    return _create_subscription(self, *args, **kwargs)


def _lean_create_publisher(self, *args, **kwargs):
    kwargs.setdefault('event_callbacks', PublisherEventCallbacks(use_default_callbacks=False))
    return _create_publisher(self, *args, **kwargs)


if not getattr(_node.Node, '_minicar_lean', False):
    _node.Node.create_subscription = _lean_create_subscription
    _node.Node.create_publisher = _lean_create_publisher
    _node.Node._minicar_lean = True


_std_spin = rclpy.spin
_CHECK_NS = 500_000_000      # 別スレッドが購読などを足したときに気付くまでの上限


def _entities(node):
    return list(node.timers), list(node.subscriptions), list(node.services)


def _needs_std(node):
    ents = _entities(node)
    return (any(True for _ in node.clients) or any(True for _ in node.waitables) or any(True for _ in node.guards)
            or any(inspect.iscoroutinefunction(e.callback) for es in ents for e in es))


def lean_spin(node, executor=None):
    """rclpy.spin(node) の代わり。モジュールの説明 (2026-12-27) を参照"""
    if executor is not None or os.environ.get('MINICAR_LEAN_SPIN', '1') == '0' or _needs_std(node):
        return _std_spin(node, executor)
    from rclpy.signals import SignalHandlerGuardCondition
    ctx = node.context
    sig = SignalHandlerGuardCondition(ctx)        # Ctrl-C・SIGTERM で待ちから起きる
    held, ws, ents = [], None, None
    try:
        with ctx.handle, sig.handle:
            while ctx.ok():
                now = _entities(node)
                if now != ents:                   # 購読・タイマーが増減したときだけ作り直す
                    if _needs_std(node):
                        break
                    for h in held:
                        h.__exit__(None, None, None)
                    held = []
                    for es in now:
                        for e in es:
                            e.handle.__enter__()
                            held.append(e.handle)
                    ents = now
                    timers, subs, srvs = now
                    th, sh, vh = ([e.handle for e in es] for es in now)
                    tm, sm, vm = ({e.handle.pointer: e for e in es} for es in now)
                    ws = _rclpy.WaitSet(len(sh), 1, len(th), 0, len(vh), 0, ctx.handle)
                ws.clear_entities()
                for h in sh:
                    ws.add_subscription(h)
                for h in th:
                    ws.add_timer(h)
                for h in vh:
                    ws.add_service(h)
                ws.add_guard_condition(sig.handle)
                ws.wait(_CHECK_NS)
                if not ctx.ok():
                    raise ExternalShutdownException()
                t_ready = ws.get_ready_entities('timer')
                s_ready = ws.get_ready_entities('subscription')
                v_ready = ws.get_ready_entities('service') if vh else ()
                for ptr in t_ready:
                    t = tm.get(ptr)
                    if t is None or t.is_canceled() or not t.handle.is_timer_ready():
                        continue
                    t.handle.call_timer()
                    t.callback()
                for ptr in s_ready:
                    s = sm.get(ptr)
                    if s is None:
                        continue
                    got = s.handle.take_message(s.msg_type, s.raw)
                    if got is not None:
                        s.callback(got[0])
                for ptr in v_ready:
                    v = vm.get(ptr)
                    if v is None:
                        continue
                    req, header = v.handle.service_take_request(v.srv_type.Request) or (None, None)
                    if req:
                        v.send_response(v.callback(req, v.srv_type.Response()), header)
    finally:
        for h in held:
            h.__exit__(None, None, None)
        sig.destroy()
    if ctx.ok():                                  # 途中でクライアントなどが増えた: 標準の spin で続ける
        _std_spin(node)


rclpy.spin = lean_spin
