#!/bin/bash
# Phase 3b: 今の車両で、低μの誤判定 (旋回・加速時の空転) と鮮度係数 0.93 の影響 (各 nocam 3 本)
cd /home/jetson/ros_ws; source install/setup.bash
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P3b
CUR="control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35"
SLIP="perception:surface_estimator.slip_threshold=0.35 perception:surface_estimator.slip_release=0.20"
$R P3b_cur_slip35 qualify_nocam 3 $CUR $SLIP
$R P3b_cur_hf10 qualify_nocam 3 $CUR planning:mppi_controller.health_speed_floor=1.0
$R P3b_cur_slip35_hf10 qualify_nocam 3 $CUR $SLIP planning:mppi_controller.health_speed_floor=1.0
echo PHASE3B_DONE
