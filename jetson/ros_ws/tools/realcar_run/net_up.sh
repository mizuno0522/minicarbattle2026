#!/bin/bash
# PC との橋の見張り役を常駐させる (橋が落ちた・網のアドレスが変わったら橋だけ作り直す)。ログは net_watch.log
S="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source $S/car_env.sh
export PYTHONNOUSERSITE=1
pgrep -f 'realcar_run/[n]et_watch.py' >/dev/null && { echo "もう動いている"; exit 0; }
nohup python3 -u $S/net_watch.py >> $S/net_watch.log 2>&1 &
echo "橋の見張りを起動 (ログ $S/net_watch.log)"
