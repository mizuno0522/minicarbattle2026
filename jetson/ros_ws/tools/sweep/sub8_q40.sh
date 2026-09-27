#!/bin/bash
# Phase 40: 壁あり attack の坂道ヘアピン入口のかすり — 機械の差 (制御の遅れ・sim の刻み) の切り分け (e5 と合意した順、30 周 ×2 ずつ)
#   ① コア分割 (SUB8_PIN=1)  ② カメラなし (nocam_atk)  ③ K 48
cd /home/jetson/ros_ws; source install/setup.bash
export ROS_DOMAIN_ID=42
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P40 SUB8_LAPS=30
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
SUB8_PIN=1 $R P40_atk_pin_30w qualify_full_atk 2 $BSU
$R P40_atk_nocam_30w qualify_nocam_atk 2 $BSU
$R P40_atk_K48_30w qualify_full_atk 2 $BSU planning:mppi_controller.n_samples=48
echo PHASE40_DONE
