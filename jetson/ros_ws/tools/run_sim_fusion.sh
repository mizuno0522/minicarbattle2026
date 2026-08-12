#!/usr/bin/env bash
# run_sim.sh と同じだが fusion_check.py も併走させる。
DUR="${1:-60}"; LABEL="${2:-lane}"; shift 2 || true; EXTRA="$*"
WS=/home/jetson/ros_ws; OUT=$WS/scratchpad
source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"
LAUNCH_LOG="$OUT/launch_${LABEL}.log"; TRACE_LOG="$OUT/trace_${LABEL}.log"; CMP_LOG="$OUT/fus_${LABEL}.log"
kill_stack() {
    local pids
    pids=$(pgrep -f "install/minicar"; pgrep -f "ros2 launch minicar"; pgrep -f "$OUT/tracer.py"; pgrep -f "$OUT/fusion_check.py")
    pids=$(echo "$pids" | sort -u | grep -E '^[0-9]+$')
    [ -n "$pids" ] && kill -9 $pids 2>/dev/null
}
echo "=== pre-clean ==="; kill_stack; sleep 2
echo "=== launching ($EXTRA) ==="
ros2 launch minicar_sim sim.launch.py rviz:=false $EXTRA > "$LAUNCH_LOG" 2>&1 &
sleep 9
python3 "$OUT/fusion_check.py" > "$CMP_LOG" 2>&1 &
ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1
grep -q "レース開始" "$LAUNCH_LOG" || ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1
echo "=== tracer ${DUR}s ==="
timeout "$DUR" python3 "$OUT/tracer.py" > "$TRACE_LOG" 2>&1
ros2 topic pub -1 /run std_msgs/Bool "data: false" >/dev/null 2>&1
sleep 1; kill_stack; sleep 2
echo "=== race started? $(grep -c 'レース開始' "$LAUNCH_LOG") ==="
grep "LAP" "$TRACE_LOG" | tail -6
