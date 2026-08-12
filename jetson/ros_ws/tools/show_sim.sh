#!/usr/bin/env bash
# RViz2 可視化つきでシムを起動し、/run を投入して周回を見せる。
# 使い方: show_sim.sh <観測秒数> [qualify_laps:=N ...]
DUR="${1:-165}"
shift || true
EXTRA="$*"

WS=/home/jetson/ros_ws
OUT=/home/jetson/ros_ws/scratchpad
export DISPLAY=:0
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

LAUNCH_LOG="$OUT/launch_show.log"
TRACE_LOG="$OUT/trace_show.log"

kill_stack() {
    local pids
    pids=$(pgrep -f "install/minicar"; pgrep -f "ros2 launch minicar"; pgrep -f "$OUT/tracer.py"; pgrep -f "rviz2 .*sim.rviz")
    pids=$(echo "$pids" | sort -u | grep -E '^[0-9]+$')
    [ -n "$pids" ] && kill -9 $pids 2>/dev/null
}

echo "=== pre-clean ==="
kill_stack
sleep 2

echo "=== launching sim WITH RViz2 (DISPLAY=$DISPLAY) $EXTRA ==="
ros2 launch minicar_sim sim.launch.py rviz:=true $EXTRA \
    > "$LAUNCH_LOG" 2>&1 &

# RViz2 は起動が重いので長めに待つ
sleep 13

echo "=== /run true ==="
ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1
if ! grep -q "レース開始" "$LAUNCH_LOG"; then
    ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1
fi

echo "=== 走行観測 ${DUR}s (RViz2 で表示中) ==="
timeout "$DUR" python3 "$OUT/tracer.py" > "$TRACE_LOG" 2>&1

echo "=== stopping ==="
ros2 topic pub -1 /run std_msgs/Bool "data: false" >/dev/null 2>&1
sleep 1
kill_stack
sleep 2
echo "=== remaining: $(pgrep -f install/minicar | grep -cE '^[0-9]+$') ==="
echo "=== race started? $(grep -c 'レース開始' "$LAUNCH_LOG") ==="
grep "LAP" "$TRACE_LOG" | tail -8
