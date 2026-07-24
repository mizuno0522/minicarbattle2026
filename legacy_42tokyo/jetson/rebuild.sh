#!/bin/bash
cd ~/ros_ws
rm -rf build install log
colcon build
source install/setup.bash
