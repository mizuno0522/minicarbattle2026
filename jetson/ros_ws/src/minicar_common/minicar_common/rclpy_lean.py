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
"""
import rclpy.node as _node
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
