#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
実車なしでスタック全体を 1 台で動かす検証用の起動ファイル。

中身は 2 つの include だけ:
  sim_host.launch.py      … 実車に無いもの (vehicle_sim, sim_viz, rviz2)
  vehicle_stack.launch.py … 実車で Jetson に載るもの (fusion〜BT)

PC をシミュレータ、Jetson を車両にして Ethernet で分けるときは、
この 2 つをそれぞれのマシンで起動する (docs/sim_split.md)。
ノードを足すときは 2 つのどちらかに足せば、1 台構成と分割構成の
両方に同時に入る。

vehicle_sim が肩代わりするもの:
  minicar_hw           (Arduino ブリッジ, カメラ)
  minicar_localization (IMU, オドメトリ)
  lane_detector / arrow_detector / parking_detector

  ros2 launch minicar_sim sim.launch.py mode:=final spawn_opponent:=true
  ros2 topic pub -1 /run std_msgs/Bool "data: true"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# 引数名 → 既定値。説明は各 include 先の DeclareLaunchArgument にある。
HOST_ARGS = {
    'inject_stuck_at_s': '-1.0',
    'wall_collision': 'true',
    'race_physics': 'false',
    'vehicle': 'm05',
    'spawn_opponent': 'false',
    'rviz': 'true',
    'rviz_config': 'sim.rviz',
    'viz': 'false',
    'use_lidar': 'true',
    'use_camera': 'false',
    'camera_lane': 'off',
    'narrow_divider': 'true',
    'arrow_dir': 'random',
    'arrow_follow': 'false',
    'arrow_sign_from_sim': 'false',
    'use_shortcut': 'true',
    'camera_backend': 'opencv',
    'unity_ros_ip': '127.0.0.1',
    # Unity の見た目と音だけ (物理・LiDAR は変わらない)。docs/unity_sim.md
    'venue': '', 'venue_chase': '0', 'car': '', 'rival_car': '', 'rival2_car': '', 'sound': 'auto',
    'start_lateral_m': '0.0',
    'start_offset_m': '0.0',
    'truth_topics': 'false',
    'rear_diag_tof': 'false',
    'range_sensors': 'none',          # いまの車に超音波・ToF は無い
    'range_flaky': '',
    'range_drop_p': '0.0',
    'range_ghost_p': '0.0',
    'rear_diag_angle_deg': '35.0',
    'throttle_deadband_rev': '0.0',
    'throttle_deadband_fwd': '0.0',
    'wheel_pulse_coast': 'false',
    'lidar_black_area': '',
    'lidar_black_p': '1.0',
    'tof_black': 'false',
    'wheel_speed_scale': '1.0',
    'lidar_mount_x_m': '0.0',
    'lidar_mount_y_m': '0.0',
    'lidar_mount_yaw_rad': '0.0',
    'rpm_model': 'false',
    'wheel_sensor': 'ideal',
    'wheel_fault': '',
    'throttle_map': 'linear',
    'lidar_latency_s': '0.0',
    # LiDAR は実車と同じ RPLIDAR A1M8 (7.2 Hz・全周・1 周のあいだの動きで歪む)。/scan_a1 → scan_deskew.py → /scan
    'lidar_rolling': 'true',
    'lidar_rate_hz': '7.2',
    'lidar_res_deg': '0.333333',
    'lidar_fov_deg': '359.666667',
    'lidar_noise_ratio': '0.005',
    # ✎ 2026-11-04: 走査面の高さ・傾き (vehicle_sim.py の lidar_pitch_deg ほか)。既定は従来どおり
    'lidar_height_m': '0.100',
    'scan_topic': '/scan_a1',
    'lidar_pitch_deg': '0.0',
    'lidar_roll_deg': '0.0',
    'lidar_pitch_per_decel_deg': '0.0',
    'lidar_vib_deg': '0.0',
    'rpm_model_max_throttle': '0.16',
    'real_fwd_gain': '10.0',
    'real_fwd_offset': '0.075',
    'real_v_max': '1.2',
    'rpm_model_fwd_gain': '10.0',
    'rpm_model_fwd_offset': '0.075',
    'rpm_model_v_max': '1.2',
    'rpm_model_kind': 'lag',
    'rpm_model_esc_gain': '0.0',
}
VEHICLE_ARGS = {
    'mode': 'qualify',
    'start_lane': '1',
    'use_mppi': '',
    'profile': 'safe',
    'vehicle': 'm05',
    'qualify_laps': '3',
    'final_duration_s': '180.0',
    'opponent_cam': 'false',
    'use_camera': 'false',
    'fusion': 'true',
    'camera_lane': 'off',
    'use_shortcut': 'true',
    # 自己位置は実機と同じく車載センサから推定する (odometry_node の初期位置 = スタート位置)
    'truth_topics': 'false',
    'start_offset_m': '0.0',
    'start_lateral_m': '0.0',
    'rear_diag_angle_deg': '35.0',
    # 実機の race.launch.py と同じ切替 (実機 10/10 夕の構成を sim で走らせる時に使う)
    'v_max': '',
    'use_mag': 'true',
    'rpm_model': 'false',
    'wheel_sensor': 'ideal',
    'use_accel_speed': 'true',
    'reloc_enable': 'true',
    'lap_length_m': '28.3',
    'route_file': '',
    'route_name': '',
    'map_wall_tol_m': '',
    'match_front_far_m': '',
    'match_along_min_gain': '',
    'match_along_search_m': '',
    'front_along_gain': '',
    'wheel_scale_learn_gain': '',
    'obs_spin_max_s': '',
    'obs_min_ratio_nowheel': '',
    'obs_match_gain': '',
    'line_sight': 'false',
    'final_cars': 'false',
    'steer_tau_s': '',
    'grid_motion_comp': 'false',
    'pose_speed_err': '',
    'pose_min_gain': '',
    'pose_view_bad_ratio': '',
    'pose_view_tol_m': '',
    'scan_latency_s': '',
    'health_age_grace_s': '0.17',
    'scan_deskew': 'true',
    'stall_check': '',
    'wheel_speed_window_s': '',
    'ff_gain': '',
    'ff_offset': '',
    'traction_control': '',
}


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('minicar_sim'), 'launch')

    def include(name, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments={k: LaunchConfiguration(k) for k in args}.items())

    declared = {**HOST_ARGS, **VEHICLE_ARGS}
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in declared.items()]
        + [include('sim_host.launch.py', HOST_ARGS),
           include('vehicle_stack.launch.py', VEHICLE_ARGS)])
