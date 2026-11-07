#!/bin/bash
# ✎ 11/8 1:4x 段 3 の強制ブレーキの真因: 照合の前後の補正を速さへ返す (obs_match_gain 0.3) → 0 の A/B。むだ時間 0.10 は yaml に入れ済み
# ✎ 壁の余裕 0.35 は段 2 を悪くした (不採用) → むだ時間の補償だけ
# + 舵のむだ時間の補償 delay_comp_s 0.10 (10/14 sim の推奨・実機 1 本で振れ半分)
# 11/7 夜: U ターン出口のすき間の真因 (壁コストに位置の不確かさが無い) → wall_inf_m 0.25 → 0.35 の A/B (段 3・2 を 3 本ずつ)
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export RUN=run_f.sh FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08' ROUTE=outer_u2
export SPD='real_fwd_gain:=12.0 real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060'
export EXTRA='ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693 wheel_speed_window_s:=0.0 obs_match_gain:=0.0'
unset TUNE

NEED=3 STAGES=3 TAG=qmg3 bash $D/q10r.sh
echo ABDONE >> $D/qmg3.log
