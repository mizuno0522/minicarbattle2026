#!/bin/bash
# Phase 39: 壁あり attack で坂道のヘアピン手前 (6.3〜8.4, 1.9〜3.1) の速度上限 1.8 / 1.6 m/s (30 周 ×3 ずつ)
cd /home/jetson/ros_ws; source install/setup.bash
export ROS_DOMAIN_ID=42
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P39 SUB8_LAPS=30
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
Z18="planning_attack:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7;6.3,1.9,8.4,3.1,1.8'"
Z16="planning_attack:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7;6.3,1.9,8.4,3.1,1.6'"
for i in 0 1 2; do
  SUB8_I0=$i $R P39_atk_z18_30w qualify_full_atk 1 $BSU $Z18
  SUB8_I0=$i $R P39_atk_z16_30w qualify_full_atk 1 $BSU $Z16
done
echo PHASE39_DONE
