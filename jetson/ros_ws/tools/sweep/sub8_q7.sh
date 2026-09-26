#!/bin/bash
# Phase 7: 今の車両の最良構成 B × 新しい線 (罰則つき) と、他シナリオでの頑健性
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P7
SP=/home/jetson/ros_ws/scratchpad/sub8
B="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 sim:vehicle_sim.brake_slip_underspeed=true"
$R P7_B_nlp40 qualify_nocam 3 $B route:file=$SP/route_nlp_m0.40_w3_ww200.yaml
$R P7_B_nlp45 qualify_nocam 3 $B route:file=$SP/route_nlp_m0.45_w3_ww200.yaml
$R P7_B qualify_tof 2 $B
$R P7_B qualify_full 2 $B
$R P7_B qualify_stuck 2 $B
$R P7_base_bsu qualify_nocam 2 sim:vehicle_sim.brake_slip_underspeed=true
echo PHASE7_DONE
