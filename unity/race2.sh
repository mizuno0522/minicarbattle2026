#!/bin/bash
# Unity で 2 台レース (青 vs 黄)。PC 1 台で動かす。
#
#   ./unity/race2.sh [周回数(既定 3 = 予選と同じ 3 周の合計タイム勝負)]
#
# 青と黄はそれぞれ vehicle_sim + 車両スタック一式を別の ROS_DOMAIN_ID で動かす
# (トピック名が絶対パスなので、ドメインで分けると 2 台がぶつからない)。
#   青 (ドメイン 81): MPPI         … Unity がカメラ画像も描く
#   黄 (ドメイン 82): Pure Pursuit … カメラなし (LiDAR で走る)
# race_relay.py が黄の姿勢を青のドメインへ転送し、Unity が 2 台とも描く。
#
# スタートは規約のスタートライン (p.21/24: 2.50 / 4.30 / 6.10 m) から: 黄がライン 3、青がライン 2 (1.80 m 差)。
#   入れ替えは BLUE_AHEAD_M=3.787 YELLOW_AHEAD_M=1.987。周回は各車が自分のスタートから数える。
# 2026-09-27 から相手は実体として扱う (race_physics:=true = vehicle_sim_race.py):
#   車どうしの衝突 (車体に収まる 4 円・剛体の衝撃を半分ずつ)、相手を LiDAR・超音波・ToF に写す (仕様の視野・遮蔽)、
#   /opponent_info は sim からは出さない (RIVAL_OPPONENT_INFO=1 のときだけ LiDAR の検出から)。2 台の位置は ~/.ros/log/race2_pose_81.csv / _82.csv。
# 環境変数: BLUE_HOST=jetson (青のスタックを Jetson で)、BLUE_PROFILE / YELLOW_PROFILE (既定 safe)、PLAYER、RECORD。
# 記録した相手と走るなら unity/race_ghost.sh (ゴースト)。
# Ctrl-C で全部止まる。ログは ~/.ros/log/race2_*.log
# (set -u は ROS の setup.bash が未定義変数を参照するので使わない)
LAPS="${1:-3}"
BLUE_DOMAIN=81
YELLOW_DOMAIN=82
REPO="$(cd "$(dirname "$0")/.." && pwd)"
LOG="$HOME/.ros/log"
mkdir -p "$LOG"

export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source "$REPO/jetson/ros_ws/install/setup.bash"
source "$HOME/ros2_unity_ws/install/setup.bash"

# 予選の条件: ⑤狭い道の中央仕切りあり (レギュレーション p.30-31「試走会/予選/決勝すべてで設置」)、
# ⑥矢印は進行方向のみ
# race_physics:=true = 2 台レース用の vehicle_sim_race.py (車どうしの衝突・相手を LiDAR/超音波/ToF に写す・
# LiDAR 検出からの /opponent_info は RIVAL_OPPONENT_INFO=1 のときだけ)。2026-09-27
COMMON="rviz:=false use_lidar:=true narrow_divider:=true arrow_dir:=center qualify_laps:=$LAPS unity_player:=none race_physics:=true"
# 青の車両スタックをどこで動かすか: pc (既定、1 台の PC で両方) / jetson (PC は青の sim_host だけ。Jetson で
#   ROS_DOMAIN_ID=81 の vehicle_stack.launch.py use_camera:=true use_mppi:=true を起動する。DDS は有線に向けておく)
BLUE_HOST="${BLUE_HOST:-pc}"
# スタート位置 = 規約のスタートライン (p.21/24: 2.50 / 4.30 / 6.10 m、車の前端をそろえる)。青がライン 2、黄がライン 3
BLUE_AHEAD_M="${BLUE_AHEAD_M:-1.987}"
YELLOW_AHEAD_M="${YELLOW_AHEAD_M:-3.787}"
# 2 台の位置と距離を CSV に (~/.ros/log/race2_pose_81.csv / _82.csv)
export RACE_POSE_LOG="${RACE_POSE_LOG:-$LOG/race2_pose}"
PIDS=()
source "$REPO/unity/lidar_model.sh"   # LIDAR=ust|a1m8
cleanup() {
  trap - INT TERM
  echo "停止中..."
  local stop=()
  for d in $BLUE_DOMAIN $YELLOW_DOMAIN; do
    ROS_DOMAIN_ID=$d timeout 5 ros2 topic pub -1 /run std_msgs/Bool "data: false" >/dev/null 2>&1 &
    stop+=($!)
  done
  wait "${stop[@]}" 2>/dev/null
  # Unity は TERM で正常終了させる (録画中なら mp4 を閉じてから終わる)
  [ -n "${UNITY_PID:-}" ] && kill -TERM "$UNITY_PID" 2>/dev/null
  ALL=(); for p in "${PIDS[@]}"; do ALL+=($(pstree -p "$p" 2>/dev/null | grep -oE "\([0-9]+\)" | tr -d "()")); done
  kill -INT "${PIDS[@]}" 2>/dev/null
  for _ in $(seq 20); do
    kill -0 "${PIDS[@]}" 2>/dev/null || break
    sleep 0.5
  done
  # 残った子 (ros2 launch / ros2 run の下のノード・endpoint) は、自分が起動したプロセスの子孫だけを止める。
  # ★名前で pkill すると、後始末が遅れたときに次に起動したレースのノードまで止めてしまう (2026-09-27 に 2 回起きた)
  for p in "${PIDS[@]}"; do kill_tree "$p"; done
  for c in $(pgrep -P $$ 2>/dev/null); do kill_tree "$c"; done   # 裏で待っていたコマンドなど
  [ ${#ALL[@]} -gt 0 ] && kill -9 "${ALL[@]}" 2>/dev/null
}
kill_tree() { local c; for c in $(pgrep -P "$1" 2>/dev/null); do kill_tree "$c"; done; kill -9 "$1" 2>/dev/null; }
trap 'cleanup; exit 0' INT TERM

if [ "$BLUE_HOST" = jetson ]; then
  echo "青 (MPPI) の sim を PC で起動: ドメイン $BLUE_DOMAIN (車両スタックは Jetson)"
  # Jetson の青スタックは自車位置を推定するので、初期位置 (sim_host と同じ start_offset_m) を Jetson 側でも渡す
  echo "  Jetson 側の引数: start_offset_m:=$BLUE_AHEAD_M start_lateral_m:=0.0 (sim_host と同じ値)"
  ROS_DOMAIN_ID=$BLUE_DOMAIN ros2 launch minicar_sim sim_host.launch.py \
    rviz:=false use_lidar:=true narrow_divider:=true arrow_dir:=center unity_player:=none race_physics:=true \
    use_camera:=true camera_backend:=unity start_offset_m:=$BLUE_AHEAD_M $LIDAR_SIM_ARGS \
    > "$LOG/race2_blue.log" 2>&1 &
else
  echo "青 (MPPI) を起動: ドメイン $BLUE_DOMAIN"
  ROS_DOMAIN_ID=$BLUE_DOMAIN ros2 launch minicar_sim sim.launch.py $COMMON profile:=${BLUE_PROFILE:-safe} \
    use_camera:=true camera_backend:=unity use_mppi:=true start_offset_m:=$BLUE_AHEAD_M $LIDAR_SIM_ARGS $LIDAR_STACK_ARGS \
    > "$LOG/race2_blue.log" 2>&1 &
fi
PIDS+=($!)
start_deskew $BLUE_DOMAIN "$LOG/race2_deskew_blue.log"

echo "黄 (Pure Pursuit) を起動: ドメイン $YELLOW_DOMAIN"
ROS_DOMAIN_ID=$YELLOW_DOMAIN ros2 launch minicar_sim sim.launch.py $COMMON \
  profile:=${YELLOW_PROFILE:-safe} use_camera:=false camera_backend:=unity use_mppi:=false start_offset_m:=$YELLOW_AHEAD_M $LIDAR_SIM_ARGS $LIDAR_STACK_ARGS \
  > "$LOG/race2_yellow.log" 2>&1 &
PIDS+=($!)
start_deskew $YELLOW_DOMAIN "$LOG/race2_deskew_yellow.log"

python3 "$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_relay.py" \
  --src-domain $YELLOW_DOMAIN --dst-domain $BLUE_DOMAIN > "$LOG/race2_relay.log" 2>&1 &
PIDS+=($!)
# 青の姿勢も黄のドメインへ (車どうしの衝突・検出は、両方の sim が相手の姿勢で判定する)
python3 "$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_relay.py" \
  --src-domain $BLUE_DOMAIN --dst-domain $YELLOW_DOMAIN > "$LOG/race2_relay_b2y.log" 2>&1 &
PIDS+=($!)
# 黄の占有格子も転送して、Unity の全景に 2 台ぶん重ねる
python3 "$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_relay.py" \
  --src-domain $YELLOW_DOMAIN --dst-domain $BLUE_DOMAIN --msg grid \
  --src-topic /fusion/local_map --dst-topic /sim/rival_local_map > "$LOG/race2_relay_grid.log" 2>&1 &
PIDS+=($!)
# 黄の周回数も転送する (Unity の Lap 表示とゴール判定を lap_counter と同じにする)
python3 "$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_relay.py" \
  --src-domain $YELLOW_DOMAIN --dst-domain $BLUE_DOMAIN --msg int32 \
  --src-topic /lap_count --dst-topic /sim/rival_lap_count > "$LOG/race2_relay_lap.log" 2>&1 &
PIDS+=($!)

# RECORD=~/Videos/race.mp4 ./unity/race2.sh で Unity の画面を録画 (ffmpeg が要る)
# 録画はスタートのカウントダウンから始まる。起動直後から録るなら RECORD_FROM=start
# UNITY_ARGS="-camghost" で車載カメラに相手の車を写さない (既定は写す)
REC_ARGS=()
[ -n "${RECORD:-}" ] && REC_ARGS=(-record "$RECORD" -recordfps "${RECORD_FPS:-30}" -recordwidth "${RECORD_WIDTH:-1280}" -recordfrom "${RECORD_FROM:-countdown}")
"${PLAYER:-$REPO/unity/MinicarSim/Build/MinicarSim.x86_64}" -rosip 127.0.0.1 \
  -ownlabel "BLUE (MPPI)" -rivallabel "YELLOW (PP)" -laps "$LAPS" "${REC_ARGS[@]}" ${UNITY_ARGS:-} \
  -logFile "$LOG/race2_unity.log" &
UNITY_PID=$!
PIDS+=($UNITY_PID)

echo "起動待ち..."
if [ "$BLUE_HOST" = jetson ]; then
  echo "Jetson の車両スタック (ドメイン $BLUE_DOMAIN の /behavior/state) を待つ (最大 30 分)"
  ROS_DOMAIN_ID=$BLUE_DOMAIN timeout 1800 bash -c 'until ros2 topic info --no-daemon /behavior/state 2>/dev/null | grep -q "Publisher count: [1-9]"; do sleep 2; done' &
  wait $!
  # /run の購読者 (race_manager・BT・cmd_arbiter) がそろうまで待つ (揃う前の /run は受け取り損ねる)
  ROS_DOMAIN_ID=$BLUE_DOMAIN timeout 60 bash -c 'until [ "$(ros2 topic info --no-daemon /run 2>/dev/null | sed -n "s/Subscription count: //p")" -ge 3 ] 2>/dev/null; do sleep 1; done' &
  wait $!
fi
# PC の車は、準備ができたかをログで見る (✎ 2026-09-28。ros2 topic list / echo で問い合わせると、1 回ごとに
# DDS に参加し直すので負荷が高いと数十秒かかった)。/run の購読者がそろうのは race_start.py が待つ
ready() {   # ready <ログ> <文字列>...: すべての行が出たら 0
  local f=$1; shift
  for p in "$@"; do grep -aq "$p" "$f" 2>/dev/null || return 1; done
}
T_WAIT=$SECONDS
LOGS=("$LOG/race2_yellow.log"); [ "$BLUE_HOST" = jetson ] || LOGS+=("$LOG/race2_blue.log")
for f in "${LOGS[@]}"; do
  until ready "$f" "BehaviorTreeNode started" "RaceManager started" "CmdArbiter started"; do
    [ $((SECONDS - T_WAIT)) -gt 180 ] && { echo "★$(basename $f) の車両スタックが起動しない"; break; }
    sleep 0.5
  done
done
# 青は Unity のカメラ画像が流れ始めてから (arrow_detector 等が揃ってから) スタート
until ready "$LOG/race2_blue.log" "RegisterPublisher(/camera/image_raw"; do
  [ $((SECONDS - T_WAIT)) -gt 180 ] && { echo "★Unity のカメラ画像が来ない"; break; }
  sleep 0.5
done
sleep 2

echo "スタート! (カウントダウン 5 秒)"
# 2 台へ同時に /run (ドメインごとの ros2 topic pub だと到着が 2.7 秒ずれた)
python3 "$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_start.py" $BLUE_DOMAIN $YELLOW_DOMAIN
# 1 回の /run は、DDS の接続が完全につながる前だと落ちる。Jetson 側だけ数回送り直す (PC 内の黄は同時送信で届く)
if [ "$BLUE_HOST" = jetson ]; then
  ROS_DOMAIN_ID=$BLUE_DOMAIN timeout 10 ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1 &
  wait $!
fi

echo "走行中 ($LAPS 周)。Unity の [L] で表示切替 (AI チャレンジ風 → RViz 風 → 追従)。Ctrl-C で終了"
BLUE_RESULT="$LOG/race2_blue.log"
if [ "$BLUE_HOST" = jetson ]; then   # 青の race_manager は Jetson 側。/rosout から拾う
  BLUE_RESULT="$LOG/race2_blue_jetson.log"; : > "$BLUE_RESULT"
  ROS_DOMAIN_ID=$BLUE_DOMAIN ros2 topic echo /rosout rcl_interfaces/msg/Log --field msg 2>/dev/null \
    | grep --line-buffered -E "LAP [0-9]+ 完了|予選終了" > "$BLUE_RESULT" &
  PIDS+=($!)
fi
until grep -q "予選終了" "$BLUE_RESULT" && grep -q "予選終了" "$LOG/race2_yellow.log"; do sleep 1; done

echo ""
echo "=== 結果 ==="
printf "青 (MPPI):         "; grep "予選終了" "$BLUE_RESULT" | sed 's/.*=== //; s/ ===//'
printf "黄 (Pure Pursuit): "; grep "予選終了" "$LOG/race2_yellow.log" | sed 's/.*=== //; s/ ===//'
echo "(Ctrl-C で終了)"
# wait は子が全部終わるまで戻らないので、シグナルを受けられるよう短く待ち続ける
while kill -0 "$UNITY_PID" 2>/dev/null; do sleep 1; done
cleanup
