#!/bin/bash
# Phase 5: 今の車両の最良構成 × 走行ラインの候補 (各 nocam 3 本)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P5
SP=/home/jetson/ros_ws/scratchpad/sub8
BEST="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10"
$R P5_best_nlw3 qualify_nocam 3 $BEST route:file=$SP/route_nl_b14_w3.yaml
$R P5_best_nlw1 qualify_nocam 3 $BEST route:file=$SP/route_nl_b14_w1.yaml
$R P5_best_rl qualify_nocam 3 $BEST route:file=$SP/route_rl_r1e-3.yaml
echo PHASE5_DONE
