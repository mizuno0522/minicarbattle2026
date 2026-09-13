# minicar_bringup/config

各パッケージの `config/*.yaml` が実際の設定ファイルです。
大会当日に変えたいものだけをここにまとめる運用にする場合は、
`race.launch.py` の `parameters=` に本ディレクトリのファイルを追加してください。

現状、当日に触る可能性が高いのは以下です。

| 項目 | ファイル | パラメータ |
|---|---|---|
| 予選/決勝の切替 | 起動引数 | `mode:=qualify` / `mode:=final` |
| スタートレーン | 起動引数 | `start_lane:=1/2/3` |
| 追従器 (MPPI / Pure Pursuit) | 起動引数 | `use_mppi:=true/false` (空なら `minicar_behavior/config/behavior.yaml`) |
| 速度上限の一括指定 | 起動引数 | `v_max:=0.6` (空なら各 yaml。cmd_arbiter.max_speed_mps + lane_follow/mppi/local_planner の v_max) |
| デバッグ録画 (rosbag) | 起動引数 | `record:=true/false` (既定 true)、`bag_dir:=~/bags` |
| 最高速度 | `minicar_control/config/control.yaml` | `lane_follow_controller.v_max` |
| 1周の距離 | `minicar_localization/config/localization.yaml` | `lap_counter.lap_length_m` |
| トンネル判定の輝度 | `minicar_perception/config/perception.yaml` | `zone_estimator.tunnel_enter_brightness` |
| 床色の許容幅 | `minicar_perception/config/perception.yaml` | `lane_detector.floor_ab_threshold` |
