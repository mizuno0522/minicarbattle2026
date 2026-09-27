#!/bin/bash
# Phase 38: 切り分け — 新しい main のまま壁の剛体化だけ切った attack (30 周 ×2)。P36b (旧コード・壁なし) は 90 周無事故だった
cd /home/jetson/ros_ws; source install/setup.bash
export ROS_DOMAIN_ID=42
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P38 SUB8_LAPS=30
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
$R P38_atk_nowall_30 qualify_full_atk 2 $BSU sim:vehicle_sim.wall_collision=false
echo PHASE38_DONE
