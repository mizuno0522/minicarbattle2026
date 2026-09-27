#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Unity 描画 (unity/MinicarSim) 用にコースとカメラ諸元を JSON へ書き出す。

  python3 export_unity_course.py            # 既定の出力先へ
  python3 export_unity_course.py -o out.json

定義元は course.py (壁・ギミック・駐車枠・矢印標識・ライト) と
config/sim.yaml (カメラ・壁の高さ) のまま。Unity 側に数値を書かない
(sim の OpenCV 描画と Unity 描画が別のコースを見ることを防ぐ)。
course.py か sim.yaml を変えたら再実行して Unity をビルドし直すこと。

座標は course.py と同じ ROS 座標 (x 右/東, y 上/北, z 高さ, m)。
Unity 座標への変換は Unity 側 (RosFrame.ToUnity) でだけ行う。
"""

import argparse
import json
import os

import yaml

from course import (WALLS_M, WALL_COLORS, NARROW_DIVIDER_INDEX, GIMMICK_AREAS,
                    PARKING_SLOTS, ARROW_SIGN, LIGHT_POS, LIGHT_RIG, default_course)

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..', '..', '..', '..'))
DEFAULT_OUT = os.path.join(REPO, 'unity', 'MinicarSim', 'Assets',
                           'StreamingAssets', 'course.json')
# スタートライン 1/2/3 (規約 p.21 の図・p.24)。p.24 の寸法の数値は 250 / 180 / 180 cm だが図の線の位置と食い違う。
# 図ではスタート 2 が P2 と P3 の境の柱 (x=4.34) のすぐ右にあり、P2 の前には線が無い。そこで柱を基準に図から読んだ
# スタート 2 = 4.36 m を採り、寸法どおり 1.80 m 間隔で 2.56 / 4.36 / 6.16 m とする (図の読みは 2.71 / 4.36 / 6.11)。
# 下段レーン (下の壁 y=0.50 〜 仕切り y=1.90) を横切る白テープ (幅 5 cm)。描画用 (周回判定は中心線)。
# ★course.py に置くのが筋だが、Unity の描画にしか使わないのでここに置く
START_LINES = [('start1', 2.56, 0.50, 1.90), ('start2', 4.36, 0.50, 1.90), ('start3', 6.16, 0.50, 1.90)]
START_LINE_TAPE_M = 0.05
DEFAULT_REALISM = os.path.join(HERE, '..', 'config', 'unity_realism.yaml')
DEFAULT_ROUTE = os.path.join(REPO, 'jetson', 'ros_ws', 'src', 'minicar_planning', 'config', 'route.yaml')


def _sim_yaml(node='vehicle_sim'):
    # install 側ではなく src 側の sim.yaml を読む (編集した値をそのまま使う)
    path = os.path.join(HERE, '..', 'config', 'sim.yaml')
    with open(path, 'r') as f:
        return yaml.safe_load(f)[node]['ros__parameters']


def build(realism_file=None, route_file=None):
    p = _sim_yaml()
    v = _sim_yaml('sim_viz')
    walls = [dict(x0=w[0], y0=w[1], x1=w[2], y1=w[3], color=c,
                  divider=(i == NARROW_DIVIDER_INDEX))
             for i, (w, c) in enumerate(zip(WALLS_M, WALL_COLORS))]
    areas = [dict(name=n, x0=x0, y0=y0, x1=x1, y1=y1)
             for n, x0, y0, x1, y1 in GIMMICK_AREAS]
    slots = [dict(name=n, color=c, x0=x0, y0=y0, x1=x1, y1=y1)
             for n, c, x0, y0, x1, y1 in PARKING_SLOTS]
    return dict(
        walls=walls,
        wall_height_m=float(p.get('wall_height_m', 0.089)),
        wall_base_m=float(p.get('wall_base_m', 0.030)),     # 規約 p.34: 床から 30 mm 浮く
        wall_thickness_m=0.019,          # SPF 1x4 材の厚み
        areas=areas,
        parking_slots=slots,
        parking_tape_m=0.05,             # レギュレーション: テープ幅 5cm
        # スタートライン 1/2/3 (常設の白テープ)
        start_lines=[dict(name=n, x=x, y0=y0, y1=y1, width=START_LINE_TAPE_M) for n, x, y0, y1 in START_LINES],
        arrow_sign=dict(x=ARROW_SIGN['x'],
                        post_y0=ARROW_SIGN['post_y'][0],
                        post_y1=ARROW_SIGN['post_y'][1],
                        board_w=ARROW_SIGN['board_w'],
                        board_h=ARROW_SIGN['board_h'],
                        board_z0=ARROW_SIGN['board_z0'],
                        post_h=ARROW_SIGN['post_h'],
                        post_r=ARROW_SIGN['post_r']),
        light=dict(x=LIGHT_POS[0], y=LIGHT_POS[1], z=LIGHT_POS[2],
                   bar_ew=LIGHT_RIG['bar_ew'], bar_ns=LIGHT_RIG['bar_ns'],
                   bar_z=LIGHT_RIG['bar_z'], leg_r=LIGHT_RIG['leg_r']),
        tunnel_height_m=1.33,            # レギュレーション: 高さ 133cm・上部 OPEN
        camera=dict(width=int(p['cam_width']),
                    height=int(p['cam_height']),
                    fov_deg=min(170.0, float(p['cam_fov_deg'])),
                    mount_height_m=float(p['cam_mount_height_m']),
                    pitch_deg=float(p['cam_pitch_deg']),
                    crop_top_frac=float(p['cam_crop_top_frac']),
                    rate_hz=float(p['cam_rate_hz'])),
        # RViz (sim_viz) と同じ表示仕様: 走行軌跡の速度色と凡例バー
        viz=dict(speed_color_max_mps=float(v.get('speed_color_max_mps', 2.5)),
                 trail_max_points=int(v.get('trail_max_points', 700)),
                 trail_min_dist_m=float(v.get('trail_min_dist_m', 0.03)),
                 legend_x=-0.75, legend_y0=1.20, legend_y1=4.20),
        # コース中心線 (閉ループ, [x0, y0, x1, y1, ...])。Unity のミニマップと
        # 周回・ラップタイム・セクタ表示に使う。-route long で外周経路を選ぶ
        centerline_shortcut=_centerline(True),
        centerline_long=_centerline(False),
        # 実カメラ風の見た目 (config/unity_realism.yaml)。無ければ後処理なし
        realism=_realism(realism_file),
        # 参照線 (route.yaml の shortcut)。ミニマップに橙で描き、白い中心線は描かない
        reference_line=_reference_line(route_file),
        reference_line_name=os.path.basename(route_file) if route_file else '',
    )


def _realism(path):
    if not path or not os.path.exists(path):
        return {'enable': False}
    with open(path) as f:
        return yaml.safe_load(f) or {'enable': False}


def _reference_line(path, name='shortcut'):
    if not path or not os.path.exists(path):
        return []
    with open(path) as f:
        d = yaml.safe_load(f)
    return [round(float(v), 3) for xy in d[name]['waypoints'] for v in xy]


def _centerline(use_shortcut):
    c = default_course(use_shortcut=use_shortcut).center
    return [round(float(v), 3) for xy in c for v in xy]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-o', '--out', default=DEFAULT_OUT)
    ap.add_argument('--realism', default=DEFAULT_REALISM, help='実カメラ風の見た目の設定 (unity_realism.yaml)')
    ap.add_argument('--no-realism', action='store_true', help='従来の見た目 (後処理なし) で書き出す')
    ap.add_argument('--route', default=DEFAULT_ROUTE, help='ミニマップに描く参照線 (route.yaml)。空なら中心線だけ')
    a = ap.parse_args()
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, 'w') as f:
        json.dump(build(None if a.no_realism else a.realism, a.route), f, indent=1, ensure_ascii=False)
    print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
