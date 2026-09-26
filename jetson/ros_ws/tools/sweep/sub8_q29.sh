#!/bin/bash
# Phase 29: 構成 D の追加確認 — スタック注入・決勝の矢印ゲート (乱数)・LiDAR なし 30 周
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P29
SP=/home/jetson/ros_ws/scratchpad/sub8
LOC=$SP/route_loc_hp1.yaml
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
D="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 $BSU route:file=$LOC planning:mppi_controller.use_route_speed_cap=true planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7'"
$R P29_D qualify_stuck 4 $D
$R P29_base qualify_stuck 2 $BSU
$R P29_D final_gate 3 $D
SUB8_LAPS=30 $R P29_D_30 qualify_tof 1 $D
echo PHASE29_DONE
