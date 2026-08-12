#!/usr/bin/env bash
# シムを headless で起動し、/run を投入して tracer で観測する。
# 使い方: run_sim.sh <観測秒数> <出力ラベル> [extra launch args...]
DUR="${1:-90}"
LABEL="${2:-run}"
shift 2 || true
EXTRA="$*"

WS=/home/jetson/ros_ws
OUT=/home/jetson/ros_ws/scratchpad
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

LAUNCH_LOG="$OUT/launch_${LABEL}.log"
TRACE_LOG="$OUT/trace_${LABEL}.log"

# このシステムでは pkill -f がノードにマッチしないので pgrep+kill で明示的に殺す。
kill_stack() {
    local pids
    pids=$(pgrep -f "install/minicar"; pgrep -f "ros2 launch minicar"; pgrep -f "$OUT/tracer.py")
    pids=$(echo "$pids" | sort -u | grep -E '^[0-9]+$')
    [ -n "$pids" ] && kill -9 $pids 2>/dev/null
}

# --- 起動前に残プロセスを一掃 (前回の残骸によるノード名衝突を防ぐ) ---
echo "=== pre-clean ==="
kill_stack
sleep 2

echo "=== launching sim headless ($EXTRA) ==="
ros2 launch minicar_sim sim.launch.py rviz:=false $EXTRA \
    > "$LAUNCH_LOG" 2>&1 &

# ノード起動待ち
sleep 9

echo "=== /run true (repeat to ensure delivery) ==="
# 一発 pub -1 は配送前に終了して届かないことがあるので複数回送る
ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1

# レース開始が race_manager に届いたか確認 (届かなければもう一度送る)
if ! grep -q "レース開始" "$LAUNCH_LOG"; then
    echo "=== /run 再送 (race_manager 未開始) ==="
    ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1
fi

echo "=== tracer for ${DUR}s -> $TRACE_LOG ==="
timeout "$DUR" python3 "$OUT/tracer.py" > "$TRACE_LOG" 2>&1

echo "=== stopping ==="
ros2 topic pub -1 /run std_msgs/Bool "data: false" >/dev/null 2>&1
sleep 1
kill_stack
sleep 2
echo "=== remaining after cleanup: $(pgrep -f install/minicar | grep -cE '^[0-9]+$') ==="
echo "=== race started? ==="; grep -c "レース開始" "$LAUNCH_LOG"
echo "=== LAP lines ==="; grep "LAP" "$TRACE_LOG" | tail -8
