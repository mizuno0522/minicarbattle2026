#!/bin/bash
# 走行停止
ros2 topic pub -1 /run std_msgs/Bool "data: false"
