#!/bin/bash
# Phase 36 (やり直し): D′ = profile:=attack から二段の刻みだけ外したもの、と profile:=attack (D′ + 二段の刻み) を交互に。
# ROS_DOMAIN_ID 42 で隔離 (PC は 43)。sim は brake_slip_underspeed のみ上書き。
cd /home/jetson/ros_ws; source install/setup.bash
export ROS_DOMAIN_ID=42
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P36b
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
NO2="planning_attack:mppi_controller.arc_step2_m=0.0 planning_attack:mppi_controller.n_steps1=0"
for i in 0 1 2 3; do
  SUB8_I0=$i $R P36b_Dp qualify_nocam_atk 1 $BSU $NO2
  SUB8_I0=$i $R P36b_atk qualify_nocam_atk 1 $BSU
done
for i in 0 1 2; do
  SUB8_I0=$i SUB8_LAPS=30 $R P36b_Dp_30 qualify_full_atk 1 $BSU $NO2
  SUB8_I0=$i SUB8_LAPS=30 $R P36b_atk_30 qualify_full_atk 1 $BSU
done
echo PHASE36_DONE
