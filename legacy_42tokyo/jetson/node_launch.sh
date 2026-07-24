#!/bin/bash
cd ~/ros_ws
source install/setup.bash
ros2 launch imu_node imu_node.launch.py&
ros2 launch tof_node tof_node.launch.py&
