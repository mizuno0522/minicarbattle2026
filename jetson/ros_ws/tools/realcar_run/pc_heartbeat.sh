#!/bin/bash
# PC で動かす: 車へ 1 Hz の心拍 (橋はこれで「PC とつながっている」を /net/pc_link に出す)。PC のドメインは 42 のまま
ros2 topic pub -r 1 /pc/heartbeat std_msgs/msg/Empty "{}"
