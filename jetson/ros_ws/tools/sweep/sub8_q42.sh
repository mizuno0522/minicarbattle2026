#!/bin/bash
# Phase 42: シャシ TT-02 (4WD・WB 0.257・幅 0.22・全長 0.47) で再検証。M-05 (FF・WB 0.210・幅 0.19) と比べる。
#   モーター力・重量・μ は同じ (シャシの差だけを見る)。TT-02 の値は 798513e (M-05 化) の前の値。
cd /home/jetson/ros_ws; source install/setup.bash
export ROS_DOMAIN_ID=42
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P42
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
TT="sim:vehicle_sim.wheelbase_m=0.257 sim:vehicle_sim.drivetrain=all sim:vehicle_sim.drive_load_share=0.50 sim:vehicle_sim.vehicle_half_width_m=0.11 sim:vehicle_sim.wall_disc_radius_m=0.11 sim:vehicle_sim.wall_disc_offsets_m=[0.0,0.13,0.26] sim:sim_viz.vehicle_length_m=0.47 sim:sim_viz.vehicle_width_m=0.22 sim:sim_viz.wheelbase_m=0.257 planning:local_planner.max_curvature_1pm=1.7 planning:local_planner.min_clearance_m=0.1548 planning:path_follow_controller.wheelbase_m=0.257 planning:mppi_controller.wheelbase_m=0.257 planning:mppi_controller.k_vehicle_1pm=1.74 planning:mppi_controller.disc_radius_m=0.11 planning:mppi_controller.disc_centers_m=[0.0,0.13,0.26] planning:mppi_controller.wall_floor_m=0.14 behavior:behavior_tree_node.plan_min_clearance_m=0.13 control:overtake_controller.vehicle_width_m=0.22 perception:zone_estimator.vehicle_width_m=0.22 perception:parking_detector.vehicle_half_width_m=0.11"
TTENV="0.11;0.0,0.13,0.26"
for i in 0 1 2 3; do
  SUB8_I0=$i $R P42_M05_safe qualify_nocam 1 $BSU
  SUB8_I0=$i MINICAR_BODY_DISCS=$TTENV $R P42_TT02_safe qualify_nocam 1 $BSU $TT
  SUB8_I0=$i $R P42_M05_atk qualify_nocam_atk 1 $BSU
  SUB8_I0=$i MINICAR_BODY_DISCS=$TTENV $R P42_TT02_atk qualify_nocam_atk 1 $BSU $TT
done
export SUB8_PIN=1 SUB8_LAPS=30
MINICAR_BODY_DISCS=$TTENV $R P42_TT02_safe_30 qualify_full 2 $BSU $TT
MINICAR_BODY_DISCS=$TTENV $R P42_TT02_atk_30 qualify_full_atk 2 $BSU $TT
echo PHASE42_DONE
