#!/bin/bash
# 青 (MPPI・Jetson) 対 ゴースト (記録した黄の走りの再生) の 2 台レース。PC 側。
#   ./unity/race_ghost.sh [周回数]            # 既定のゴースト: unity/ghosts/yellow_mppi_safe_line3_solo.csv
#   LIDAR=a1m8 ./unity/race_ghost.sh 3     # 今の車 (A1M8・超音波 ToF なし) の構成。unity/lidar_model.sh
#   GHOST_CSV=<race2_pose_82.csv など> RECORD=~/Videos/x.mp4 ./unity/race_ghost.sh 3
# ゴースト = race2.sh が記録した相手の走り (race2_pose_<ドメイン>.csv の自車列) を /sim/rival_state として再生する。
# 毎回同じ相手なので、MPPI の修正を同じ条件で比べられる。相手の走行スタックは動かさない。
# 青の sim はドメイン 81 (race_physics:=true)。Jetson の vehicle_stack (ROS_DOMAIN_ID=81) を待ってスタート。DDS は有線に向けておく。
LAPS="${1:-3}"; D=81; REPO="$(cd "$(dirname "$0")/.." && pwd)"; LOG=$HOME/.ros/log; mkdir -p "$LOG"
export PYTHONNOUSERSITE=1
export RACE_POSE_LOG="${RACE_POSE_LOG:-$LOG/race2_pose}"
source /opt/ros/humble/setup.bash; source "$REPO/jetson/ros_ws/install/setup.bash"; source "$HOME/ros2_unity_ws/install/setup.bash"
GHOST_CSV="${GHOST_CSV:-$REPO/unity/ghosts/yellow_mppi_safe_line3_solo.csv}"
PIDS=()
source "$REPO/unity/lidar_model.sh"   # LIDAR=ust|a1m8
cleanup() {
  trap - INT TERM
  ROS_DOMAIN_ID=$D timeout 5 ros2 topic pub -1 /run std_msgs/Bool "data: false" >/dev/null 2>&1
  [ -n "${UNITY_PID:-}" ] && kill -TERM "$UNITY_PID" 2>/dev/null
  ALL=(); for p in "${PIDS[@]}"; do ALL+=($(pstree -p "$p" 2>/dev/null | grep -oE "\([0-9]+\)" | tr -d "()")); done
  kill -INT "${PIDS[@]}" 2>/dev/null
  for _ in $(seq 20); do kill -0 "${PIDS[@]}" 2>/dev/null || break; sleep 0.5; done
  # 残った子 (ros2 launch / ros2 run の下のノード・endpoint) は、自分が起動したプロセスの子孫だけを止める。
  # ★名前で pkill すると、後始末が遅れたときに次に起動したレースのノードまで止めてしまう (2026-09-27 に 2 回起きた)
  for p in "${PIDS[@]}"; do kill_tree "$p"; done
  for c in $(pgrep -P $$ 2>/dev/null); do kill_tree "$c"; done   # 裏で待っていたコマンドなど
  [ ${#ALL[@]} -gt 0 ] && kill -9 "${ALL[@]}" 2>/dev/null
}
kill_tree() { local c; for c in $(pgrep -P "$1" 2>/dev/null); do kill_tree "$c"; done; kill -9 "$1" 2>/dev/null; }
trap 'cleanup; exit 0' INT TERM
echo "青 (MPPI) の sim を PC で起動: ドメイン $D。相手はゴースト ($(basename $GHOST_CSV))"
# Jetson の青スタックは自車位置を推定するので、初期位置 (sim_host と同じ start_offset_m) を Jetson 側でも渡す
echo "  Jetson 側の引数: start_offset_m:=${BLUE_AHEAD_M:-1.987} start_lateral_m:=0.0 (sim_host と同じ値)"
ROS_DOMAIN_ID=$D ros2 launch minicar_sim sim_host.launch.py race_physics:=true rviz:=false use_lidar:=true narrow_divider:=true arrow_dir:=center \
  unity_player:=none use_camera:=true camera_backend:=unity start_offset_m:=${BLUE_AHEAD_M:-1.987} range_sensors:=${BLUE_RANGE:-all} rear_diag_tof:=${REAR_DIAG_TOF:-false} ${CAR_SIM_ARGS//+/ } $LIDAR_SIM_ARGS > "$LOG/race2_blue.log" 2>&1 &
PIDS+=($!)
start_deskew $D "$LOG/race2_deskew_blue.log"
ROS_DOMAIN_ID=$D ros2 run minicar_sim ghost_replay.py "$GHOST_CSV" > "$LOG/race2_ghost.log" 2>&1 &
PIDS+=($!)
# 2 台目のゴースト (GHOST2_CSV、/sim/rival2_state。止まった車をもう 1 台置く回帰の場面用)
if [ -n "${GHOST2_CSV:-}" ]; then
  ROS_DOMAIN_ID=$D GHOST_RATE=1.0 GHOST_TOPIC=/sim/rival2_state ros2 run minicar_sim ghost_replay.py "$GHOST2_CSV" > "$LOG/race2_ghost2.log" 2>&1 &
  PIDS+=($!)
fi
REC_ARGS=()
[ -n "${RECORD:-}" ] && REC_ARGS=(-record "$RECORD" -recordfps 30 -recordwidth "${RECORD_WIDTH:-1280}" -recordfrom countdown)
"${PLAYER:-$REPO/unity/MinicarSim/Build/MinicarSim.x86_64}" -rosip 127.0.0.1 -ownlabel "BLUE (MPPI)" -rivallabel "GHOST (PP)" \
  -laps "$LAPS" "${REC_ARGS[@]}" ${UNITY_ARGS:-} -logFile "$LOG/race2_unity.log" &
UNITY_PID=$!; PIDS+=($UNITY_PID)
echo "Jetson の車両スタック (ドメイン $D の /behavior/state) を待つ (最大 30 分)"
ROS_DOMAIN_ID=$D timeout 1800 bash -c 'until ros2 topic info --no-daemon /behavior/state 2>/dev/null | grep -q "Publisher count: [1-9]"; do sleep 2; done' &
wait $!
echo "Jetson を検出"
# /run の購読者 (race_manager・BT・cmd_arbiter) がそろうまで待つ。/behavior/state が出た直後はまだ揃っておらず、
# /run を受け取り損ねて IDLE のまま止まったことがあった (2026-09-27)
ROS_DOMAIN_ID=$D timeout 60 bash -c 'until [ "$(ros2 topic info --no-daemon /run 2>/dev/null | sed -n "s/Subscription count: //p")" -ge 3 ] 2>/dev/null; do sleep 1; done' &
wait $!
ROS_DOMAIN_ID=$D timeout 20 ros2 topic echo --once /behavior/state >/dev/null 2>&1 &
wait $!
ROS_DOMAIN_ID=$D timeout 30 ros2 topic echo --once /camera/image_raw --no-arr >/dev/null 2>&1 &
wait $!
sleep 2
echo "スタート! (カウントダウン 5 秒)"
python3 "$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_start.py" $D
# 1 回の /run は、DDS の接続が完全につながる前だと落ちる (v6 で起きた)。M-05 の手順どおり数回送る
ROS_DOMAIN_ID=$D timeout 10 ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1 &
wait $!
ROS_DOMAIN_ID=$D ros2 topic echo /rosout rcl_interfaces/msg/Log --field msg 2>/dev/null | grep --line-buffered -E "LAP [0-9]+ 完了|予選終了" > "$LOG/race2_blue_jetson.log" &
PIDS+=($!)
echo "走行中 ($LAPS 周)"
until grep -q "予選終了" "$LOG/race2_blue_jetson.log"; do sleep 1; done
echo ""; echo "=== 結果 ==="
printf "青 (MPPI): "; grep "予選終了" "$LOG/race2_blue_jetson.log" | sed 's/.*=== //; s/ ===//'
echo "(ゴースト: $(basename "$GHOST_CSV")。記録の合計は unity/ghosts/README.md)"
while kill -0 "$UNITY_PID" 2>/dev/null; do sleep 1; done
cleanup
