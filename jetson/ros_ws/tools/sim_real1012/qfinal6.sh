#!/bin/bash
# ✎ 21:4x 最終: qw の構成 + 舵のむだ時間の補償 0.10 (planning vehicle_m05real.yaml)。壁の余裕 0.35 は不採用
# ✎ 21:1x 強制ブレーキの速さを融合に (front_aeb_speed: fusion) してやり直し
# ✎ 21:1x 強制ブレーキの横加速度 7.0・減速の見込み decel_ff を入れてやり直し
# 11/7 夜 最終構成: sim の車 = 実機 10/29 の定常 12×(thr−0.060)、見込み・見積もりも同じ式、outer_u2、強制ブレーキの直し (yaml)、
#   植木算・通路の判定・傾きフィルタ 0.7。v3 → v2 → v1 を 10 本連続
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export RUN=run_f.sh FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08' ROUTE=outer_u2
export SPD='real_fwd_gain:=12.0 real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060'
export EXTRA='ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693 wheel_speed_window_s:=0.0'
for st in 3 2 1; do NEED=10 STAGES="$st" TAG=qv$st bash $D/q10r.sh; done
echo FINALDONE >> $D/qv1.log
