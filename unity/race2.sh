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
# スタートは同じ中心線上に縦並び: 黄が青の YELLOW_AHEAD_M (既定 2.0m) 前。
# 周回は各車が自分のスタートから数えるので、タイム比較は公平。
# ★ ゴースト対戦: 相手の車は互いのセンサに写らず、接触もしない。
#    純粋に「同じコースを同時に走ったらどちらが速いか」を見るもの。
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
COMMON="rviz:=false use_lidar:=true narrow_divider:=true arrow_dir:=center qualify_laps:=$LAPS unity_player:=none"
PIDS=()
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
  kill -INT "${PIDS[@]}" 2>/dev/null
  for _ in $(seq 20); do
    kill -0 "${PIDS[@]}" 2>/dev/null || break
    sleep 0.5
  done
  kill -9 "${PIDS[@]}" 2>/dev/null
  pkill -9 -f "[i]nstall/minicar" 2>/dev/null
  pkill -9 -f "[d]efault_server_endpoint" 2>/dev/null
}
trap 'cleanup; exit 0' INT TERM

echo "青 (MPPI) を起動: ドメイン $BLUE_DOMAIN"
ROS_DOMAIN_ID=$BLUE_DOMAIN ros2 launch minicar_sim sim.launch.py $COMMON \
  use_camera:=true camera_backend:=unity use_mppi:=true start_offset_m:=0.0 \
  > "$LOG/race2_blue.log" 2>&1 &
PIDS+=($!)

echo "黄 (Pure Pursuit) を起動: ドメイン $YELLOW_DOMAIN"
ROS_DOMAIN_ID=$YELLOW_DOMAIN ros2 launch minicar_sim sim.launch.py $COMMON \
  use_camera:=false camera_backend:=unity use_mppi:=false start_offset_m:=${YELLOW_AHEAD_M:-2.0} \
  > "$LOG/race2_yellow.log" 2>&1 &
PIDS+=($!)

python3 "$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_relay.py" \
  --src-domain $YELLOW_DOMAIN --dst-domain $BLUE_DOMAIN > "$LOG/race2_relay.log" 2>&1 &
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
"$REPO/unity/MinicarSim/Build/MinicarSim.x86_64" -rosip 127.0.0.1 \
  -ownlabel "BLUE (MPPI)" -rivallabel "YELLOW (PP)" -laps "$LAPS" "${REC_ARGS[@]}" ${UNITY_ARGS:-} \
  -logFile "$LOG/race2_unity.log" &
UNITY_PID=$!
PIDS+=($UNITY_PID)

echo "起動待ち..."
for d in $BLUE_DOMAIN $YELLOW_DOMAIN; do
  ROS_DOMAIN_ID=$d timeout 90 bash -c 'until ros2 topic list 2>/dev/null | grep -q /behavior/state; do sleep 0.5; done'
  ROS_DOMAIN_ID=$d timeout 20 ros2 topic echo --once /behavior/state >/dev/null 2>&1
done
# 青は Unity のカメラ画像が流れ始めてから (arrow_detector 等が揃ってから) スタート
ROS_DOMAIN_ID=$BLUE_DOMAIN timeout 30 ros2 topic echo --once /camera/image_raw --no-arr >/dev/null 2>&1
sleep 2

echo "スタート! (カウントダウン 5 秒)"
# 2 台へ同時に /run (ドメインごとの ros2 topic pub だと到着が 2.7 秒ずれた)
python3 "$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_start.py" $BLUE_DOMAIN $YELLOW_DOMAIN

echo "走行中 ($LAPS 周)。Unity の [L] で表示切替 (AI チャレンジ風 → RViz 風 → 追従)。Ctrl-C で終了"
until grep -q "予選終了" "$LOG/race2_blue.log" && grep -q "予選終了" "$LOG/race2_yellow.log"; do sleep 1; done

echo ""
echo "=== 結果 ==="
printf "青 (MPPI):         "; grep "予選終了" "$LOG/race2_blue.log" | sed 's/.*=== //; s/ ===//'
printf "黄 (Pure Pursuit): "; grep "予選終了" "$LOG/race2_yellow.log" | sed 's/.*=== //; s/ ===//'
echo "(Ctrl-C で終了)"
# wait は子が全部終わるまで戻らないので、シグナルを受けられるよう短く待ち続ける
while kill -0 "$UNITY_PID" 2>/dev/null; do sleep 1; done
cleanup
