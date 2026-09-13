#!/usr/bin/env bash
# sim A/B を順に回す。使い方: run_sim_ab.sh <label>=<json> ... (REPEATS 環境変数で本数)
cd /home/jetson/ros_ws
source /opt/ros/humble/setup.bash; source install/setup.bash
R="${REPEATS:-2}"
for spec in "$@"; do
  label="${spec%%=*}"; json="${spec#*=}"
  python3 scratchpad/sweep/sim_ab.py "$label" "$json" --repeats "$R"
done
echo ALL_SIM_DONE
