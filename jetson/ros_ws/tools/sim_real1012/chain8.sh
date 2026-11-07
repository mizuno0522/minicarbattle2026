#!/bin/bash
[ -n '105070' ] && tail --pid=105070 -f /dev/null; sleep 2
bash /home/jetson/ros_ws/scratchpad/sim_real1012/qfinal8.sh
bash /home/jetson/ros_ws/scratchpad/sim_real1012/rec_fast.sh
