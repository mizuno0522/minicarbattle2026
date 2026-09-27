#!/bin/bash
# Phase 43: TT-02 (4WD) で attack の再調整。4 輪で止まれるので減速度・横加速度の上限を上げられるか (3 周 nocam ×3 ずつ)
cd /home/jetson/ros_ws; source install/setup.bash
export ROS_DOMAIN_ID=42
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P43
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
TT="sim:vehicle_sim.wheelbase_m=0.257 sim:vehicle_sim.drivetrain=all sim:vehicle_sim.drive_load_share=0.50 sim:vehicle_sim.vehicle_half_width_m=0.11 sim:vehicle_sim.wall_disc_radius_m=0.11 sim:vehicle_sim.wall_disc_offsets_m=[0.0,0.13,0.26] sim:sim_viz.vehicle_length_m=0.47 sim:sim_viz.vehicle_width_m=0.22 sim:sim_viz.wheelbase_m=0.257 planning:local_planner.max_curvature_1pm=1.7 planning:local_planner.min_clearance_m=0.1548 planning:path_follow_controller.wheelbase_m=0.257 planning:mppi_controller.wheelbase_m=0.257 planning:mppi_controller.k_vehicle_1pm=1.74 planning:mppi_controller.disc_radius_m=0.11 planning:mppi_controller.disc_centers_m=[0.0,0.13,0.26] planning:mppi_controller.wall_floor_m=0.14 behavior:behavior_tree_node.plan_min_clearance_m=0.13 control:overtake_controller.vehicle_width_m=0.22 perception:zone_estimator.vehicle_width_m=0.22 perception:parking_detector.vehicle_half_width_m=0.11"
export MINICAR_BODY_DISCS="0.11;0.0,0.13,0.26"
D7="planning_attack:local_planner.decel=7.0 planning_attack:mppi_controller.decel=7.0"
A78="planning:local_planner.ay_limit=7.8 planning:mppi_controller.ay_limit=7.8"
A82="planning:local_planner.ay_limit=8.2 planning:mppi_controller.ay_limit=8.2"
for i in 0 1 2; do
  SUB8_I0=$i $R P43_TT_atk_dec7 qualify_nocam_atk 1 $BSU $TT $D7
  SUB8_I0=$i $R P43_TT_atk_ay78 qualify_nocam_atk 1 $BSU $TT $A78
  SUB8_I0=$i $R P43_TT_atk_dec7_ay78 qualify_nocam_atk 1 $BSU $TT $D7 $A78
  SUB8_I0=$i $R P43_TT_atk_ay82 qualify_nocam_atk 1 $BSU $TT $A82
done
echo PHASE43_DONE
