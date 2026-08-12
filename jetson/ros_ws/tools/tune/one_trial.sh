#!/usr/bin/env bash
# 1 試行: sim を起動 → /run 投入 → eval_run.py で採点 → 後片付け
# RViz2 は別プロセスで立てっぱなしにして、試行のたびに再起動しない。
# 使い方: one_trial.sh <周回数> <出力JSON> [タイムアウト秒]
# 矢印信号は固定する (毎周ランダムだと走行ラインが変わり、評価のノイズになる)
LAPS="${1:-2}"; OUT="${2:-/tmp/trial.json}"; TMO="${3:-90}"
WS=/home/jetson/ros_ws
source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"
kill_stack() {
    local pids
    pids=$(pgrep -f "lib/minicar"; pgrep -f "bin/ros2 launch minicar")
    pids=$(echo "$pids" | sort -u | grep -E '^[0-9]+$')
    [ -n "$pids" ] && kill -9 $pids 2>/dev/null
    return 0
}
kill_stack; sleep 2
ros2 launch minicar_sim sim.launch.py rviz:=false use_lidar:=true use_camera:=true \
    fusion:=true qualify_laps:=99 arrow_dir:=right > /tmp/trial_launch.log 2>&1 &
sleep 10
ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1
grep -q "レース開始" /tmp/trial_launch.log || \
    ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1
python3 "$WS/scratchpad/tune/eval_run.py" --laps "$LAPS" --timeout "$TMO" \
    --out "$OUT" > /tmp/trial_eval.log 2>&1
ros2 topic pub -1 /run std_msgs/Bool "data: false" >/dev/null 2>&1
sleep 1; kill_stack; sleep 2
exit 0
