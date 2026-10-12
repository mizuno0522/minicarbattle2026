"""
走行中に変えてよいパラメータの受け口 (スタックを作り直さずに速度の段を変える)。

    live_params.attach(self, {'v_max': lambda v: setattr(self, 'v_max', v), ...})

表にある名前の `ros2 param set` (SetParameters) が来たら、その場で setter を呼ぶ。
表にない名前は rclpy の既定どおり値だけ変わり、ノードの動きには効かない (起動時に読んだ値のまま)。
数値だけを扱う。変えた値は警告ログに残す (録画の /rosout から後で追えるように)。
"""
from rcl_interfaces.msg import SetParametersResult


def attach(node, table):
    def _cb(params):
        for p in params:
            if p.name not in table:
                continue
            try:
                v = float(p.value)
            except (TypeError, ValueError):
                return SetParametersResult(successful=False, reason=f'{p.name}: 数値ではない')
            table[p.name](v)
            node.get_logger().warn(f'走行中の変更: {p.name} = {v:g}')
        return SetParametersResult(successful=True)
    node.add_on_set_parameters_callback(_cb)
