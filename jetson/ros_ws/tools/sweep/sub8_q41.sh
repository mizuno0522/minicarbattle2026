#!/bin/bash
# Phase 41: 推奨 attack の裏付け — 壁あり・カメラあり・コア分割で 30 周 ×4、基準 (safe) 30 周 ×2
cd /home/jetson/ros_ws; source install/setup.bash
export ROS_DOMAIN_ID=42 SUB8_PIN=1
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P41 SUB8_LAPS=30
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
$R P41_atk_pin_30w qualify_full_atk 4 $BSU
$R P41_safe_pin_30w qualify_full 2 $BSU
echo PHASE41_DONE
