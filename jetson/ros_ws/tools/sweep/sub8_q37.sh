#!/bin/bash
# Phase 37: main (e2dc375〜、sim の壁が剛体・IMU 衝突検知) で D′ と profile:=attack の 30 周 ×3 ずつ (カメラあり)
cd /home/jetson/ros_ws
# --- main の取り込み (P36 が終わってから) ---
( cd /home/jetson/minicarbattle2026 && git pull -q --ff-only origin main )
rsync -a --exclude __pycache__ /home/jetson/minicarbattle2026/jetson/ros_ws/src/ src/
rsync -a --exclude __pycache__ /home/jetson/minicarbattle2026/jetson/ros_ws/tools/ tools/
rm -f scratchpad/sweep/*.sub8.bak           # 古い yaml で上書きしないように取り直す
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select minicar_sim minicar_behavior minicar_planning minicar_control minicar_fusion > scratchpad/sweep/sub8_q37_build.log 2>&1
source install/setup.bash
export ROS_DOMAIN_ID=42
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P37
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
NO2="planning_attack:mppi_controller.arc_step2_m=0.0 planning_attack:mppi_controller.n_steps1=0"
for i in 0 1 2; do
  SUB8_I0=$i SUB8_LAPS=30 $R P37_Dp_30w qualify_full_atk 1 $BSU $NO2
  SUB8_I0=$i SUB8_LAPS=30 $R P37_atk_30w qualify_full_atk 1 $BSU
done
echo PHASE37_DONE
