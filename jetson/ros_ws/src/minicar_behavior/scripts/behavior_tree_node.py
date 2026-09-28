#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BehaviorTree 実行ノード。

py_trees のツリーを一定周期でティックし、決定結果を
  /active_controller  … どのコントローラが車を動かすか
  /behavior/gate_direction … 矢印信号による進路指示
  /drive_cmd          … 停止など BT が直接出す指令
として publish する。

ティック周期は 20Hz。走行制御そのものは各コントローラが 30Hz、
アービタが 50Hz で回しているので、BT が遅れても車は滑らかに走り続ける。
BT は「どう走るか」ではなく「何をするか」だけを決める層に徹している。

デバッグ:
  ros2 topic echo /behavior/tree_ascii     … ツリーの状態を文字で確認
  ros2 topic echo /behavior/state          … 現在の行動ラベル
  ros2 run py_trees_ros_viewer py-trees-tree-viewer  … GUI (要インストール)
"""

import rclpy
import minicar_common.rclpy_lean  # noqa: F401  QoS イベントを作らない (rclpy の CPU 対策)
from rclpy.node import Node

import py_trees

from std_msgs.msg import String

from bt_context import BTContext
from race_tree import build_tree


class BehaviorTreeNode(Node):

    def __init__(self):
        super().__init__('behavior_tree_node')

        self.declare_parameter('tick_rate_hz', 20.0)
        self.declare_parameter('lane_min_confidence', 0.25)
        self.declare_parameter('publish_ascii_tree', True)
        self.declare_parameter('ascii_rate_hz', 2.0)
        self.declare_parameter('log_transitions', True)
        # 経路計画の枝 (採否のしきい値/ヒステリシスは BTContext が持つ)
        self.declare_parameter('use_planner', True)
        self.declare_parameter('plan_min_sources', 1)
        self.declare_parameter('planner_in_tunnel', True)
        self.declare_parameter('overtake_distance_m', 1.0)
        # 追従器を MPPI に統一する (台帳 v2)。不健全時は path_follow に縮退。
        self.declare_parameter('use_mppi', False)
        self.declare_parameter('overtake_via_mppi', True)

        p = self.get_parameter
        tick_hz = float(p('tick_rate_hz').value)
        self.publish_ascii = bool(p('publish_ascii_tree').value)
        self.log_transitions = bool(p('log_transitions').value)

        # BTContext は自前で declare_parameter を呼ぶのでノード生成後に作る
        self.ctx = BTContext(self)

        self.root = build_tree(self.ctx, {
            'lane_min_confidence': float(p('lane_min_confidence').value),
            'use_planner': bool(p('use_planner').value),
            'plan_min_sources': int(p('plan_min_sources').value),
            'planner_in_tunnel': bool(p('planner_in_tunnel').value),
            'overtake_distance_m': float(p('overtake_distance_m').value),
            'use_mppi': bool(p('use_mppi').value),
            'overtake_via_mppi': bool(p('overtake_via_mppi').value),
        })
        self.tree = py_trees.trees.BehaviourTree(self.root)
        self.tree.setup(timeout=5.0)

        self.pub_ascii = self.create_publisher(String, '/behavior/tree_ascii', 1)
        self._last_state = None

        self.create_timer(1.0 / tick_hz, self.tick)
        if self.publish_ascii:
            self.create_timer(1.0 / float(p('ascii_rate_hz').value),
                              self.publish_tree)

        self.get_logger().info(
            f"BehaviorTreeNode started ({tick_hz:.0f}Hz)\n"
            + py_trees.display.unicode_tree(self.root)
        )

    # -----------------------------------------------------------------
    def tick(self):
        # スタック判定を先に更新してから条件ノードに読ませる
        self.ctx.update_stuck()

        self.ctx.begin_tick()
        try:
            self.tree.tick()
        except Exception as e:  # noqa: BLE001
            # ツリーで例外が出ても車を暴走させない。
            # 出力を空にすればアービタが指令途絶とみなして中立へ落とす。
            self.get_logger().error(f"BT tick 中に例外: {e}")
            self.ctx.begin_tick()
        self.ctx.end_tick()

        if self.log_transitions:
            self._log_transition()

    def _log_transition(self):
        state = self.ctx.active_controller or '<stop>'
        if state != self._last_state:
            self.get_logger().info(
                f"行動遷移: {self._last_state} → {state}")
            self._last_state = state

    def publish_tree(self):
        m = String()
        m.data = py_trees.display.unicode_tree(
            self.root, show_status=True, show_only_visited=True)
        self.pub_ascii.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = BehaviorTreeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
