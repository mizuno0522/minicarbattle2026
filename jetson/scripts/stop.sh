#!/bin/bash
# 走行停止 (緊急停止兼用)
# cmd_arbiter が中立へ落とし、ESC をディスアームする。
ros2 topic pub -1 /run std_msgs/Bool "data: false"
