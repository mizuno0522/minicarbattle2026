#!/bin/bash
# Phase 44: TT-02 attack の上位案を確かめる — dec7+ay8.2 (3 周 ×3)、ay8.2 と dec7+ay7.8 の 30 周 (カメラあり・コア分割) ×2 ずつ
cd /home/jetson/ros_ws; source install/setup.bash
export ROS_DOMAIN_ID=42
R="python3 tools/sweep/sub8.py X"
export SUB8_PHASE=P44
BSU="sim:vehicle_sim.brake_slip_underspeed=true"
TT="sim:vehicle_sim.wheelbase_m=0.257 sim:vehicle_sim.drivetrain=all sim:vehicle_sim.drive_load_share=0.50 sim:vehicle_sim.vehicle_half_width_m=0.11 sim:vehicle_sim.wall_disc_radius_m=0.11 sim:vehicle_sim.wall_disc_offsets_m=[0.0,0.13,0.26] sim:sim_viz.vehicle_length_m=0.47 sim:sim_viz.vehicle_width_m=0.22 sim:sim_viz.wheelbase_m=0.257 planning:local_planner.max_curvature_1pm=1.7 planning:local_planner.min_clearance_m=0.1548 planning:path_follow_controller.wheelbase_m=0.257 planning:mppi_controller.wheelbase_m=0.257 planning:mppi_controller.k_vehicle_1pm=1.74 planning:mppi_controller.disc_radius_m=0.11 planning:mppi_controller.disc_centers_m=[0.0,0.13,0.26] planning:mppi_controller.wall_floor_m=0.14 behavior:behavior_tree_node.plan_min_clearance_m=0.13 control:overtake_controller.vehicle_width_m=0.22 perception:zone_estimator.vehicle_width_m=0.22 perception:parking_detector.vehicle_half_width_m=0.11"
export MINICAR_BODY_DISCS="0.11;0.0,0.13,0.26"
D7="planning_attack:local_planner.decel=7.0 planning_attack:mppi_controller.decel=7.0"
A78="planning:local_planner.ay_limit=7.8 planning:mppi_controller.ay_limit=7.8"
A82="planning:local_planner.ay_limit=8.2 planning:mppi_controller.ay_limit=8.2"
for i in 0 1 2; do
  SUB8_I0=$i $R P44_TT_atk_dec7_ay82 qualify_nocam_atk 1 $BSU $TT $D7 $A82
done
export SUB8_PIN=1 SUB8_LAPS=30
$R P44_TT_atk_ay82_30 qualify_full_atk 2 $BSU $TT $A82
$R P44_TT_atk_dec7_ay78_30 qualify_full_atk 2 $BSU $TT $D7 $A78
echo PHASE44_DONE
