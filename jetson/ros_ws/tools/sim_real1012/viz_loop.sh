#!/bin/bash
# 外から立てた RViz 用に sim_viz だけを動かし続ける (run.sh が 1 本ごとに落とすので、落ちたら立て直す)。ドメイン 61
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash
export ROS_DOMAIN_ID=61 CYCLONEDDS_URI=file:///home/jetson/ros_ws/scratchpad/sim_real1012/cyclonedds_lo.xml PYTHONNOUSERSITE=1
C=/home/jetson/ros_ws/install/minicar_sim/share/minicar_sim/config
nohup python3 /home/jetson/ros_ws/scratchpad/sim_real1012/truth_tf.py >> /home/jetson/ros_ws/scratchpad/sim_real1012/viz.out 2>&1 &
while true; do
  ros2 run minicar_sim sim_viz.py --ros-args --params-file $C/sim.yaml --params-file $C/vehicle_m05real.yaml -p use_shortcut:=false -p narrow_divider:=true -p car_frame:=base_link_truth >> /home/jetson/ros_ws/scratchpad/sim_real1012/viz.out 2>&1
  sleep 3
done
