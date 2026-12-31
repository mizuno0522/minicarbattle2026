#!/bin/bash
# Unity で 3 台レース (青・黄・緑)。PC 1 台で動かす。決勝 (3 分 + 駐車 1 分) の検証用 (2026-09-28)。
# 車体 (見た目だけ、物理は同じ): OWN_CAR (青)・RIVAL_CAR (黄・ゴースト)・RIVAL2_CAR (緑) = nd (ロードスター) | rx7 | b787 | ae86。空 ("") で前の車体
#
#   ./unity/race3.sh                          # 決勝・矢印は周回ごとに左右を入れ替え
#   RECORD=~/Videos/final3.mp4 ./unity/race3.sh
#   MODE=qualify LAPS=3 ./unity/race3.sh      # 予選の 3 周
#
# 3 台はそれぞれ vehicle_sim_race + 車両スタック一式を別の ROS_DOMAIN_ID で動かす (race2.sh と同じ):
#   青 (81): MPPI・カメラあり (Unity が描く。矢印を読める)
#   黄 (82) / 緑 (83): Pure Pursuit (錬成の相手役。PC の負荷も軽い)・カメラなし (LiDAR で走る)。矢印は sim から受け取る (看板に向かう間だけ。
#     カメラで見えている状態のまね。相手役なので sim の値でよい)。駐車は地図で入る
# 信号は 1 つ: 青の sim が周回ごとに切り替え、黄・緑の sim は中継で届く青の向きに従う
# スタートは規約のスタートライン 1 / 2 / 3 (p.21/24: 2.50 / 4.30 / 6.10 m) で、駐車枠は同じ番号の P1 / P2 / P3。
# race_relay.py が各車の姿勢を他の 2 台へ /sim/rival_state・/sim/rival2_state として届け、車どうしの衝突と
# LiDAR・超音波・ToF への映り込みを各車の sim が判定する。Unity は青のドメインで 3 台とも描く。
# 環境変数: MODE (final|qualify)、LAPS (予選の周回)、ARROW (alternate|random|left|right|center)、
#   BLUE_PROFILE / YELLOW_PROFILE / GREEN_PROFILE (safe|attack)、YELLOW_MPPI / GREEN_MPPI (既定 false = PP)、
#   BLUE_RANGE / YELLOW_RANGE (none (既定、今の車には超音波・ToF が無い)|all|no_tof|no_sonar|rear_sonar_only|rear_only: 前の構成で比べる検証用)、FLAKY・DROP_P・GHOST_P (青と黄のセンサを不安定に: 例 FLAKY=sonar_rear DROP_P=0.2 GHOST_P=0.05)、CAR_SIM_ARGS (青と黄の sim に足す引数、+ で区切る: 例 lidar_black_area:=7.5,0.56,10.2,3.25+wheel_speed_scale:=1.1)、REAR_DIAG_TOF (true で後ろの左右の斜めの ToF、ハード案の検証用)、FINAL_S (決勝の走行時間 [s]、既定 180。短くすると駐車のフェーズを早く試せる)、RECORD (mp4)、PLAYER、UNITY_ARGS。Ctrl-C で全部止まる。ログは ~/.ros/log/race3_*.log
# ARROW の既定は規約 p.30 の「試走会・決勝ラウンド: ランダムで左右矢印表示」どおり random (左右のどちらかが毎周ランダム。同じ向きが続くこともある)。
#   ✎ 2026-12-28 前の既定は alternate (周回ごとに必ず左右を入れ替える)。両側を同じ回数ずつ試したいときは ARROW=alternate
MODE="${MODE:-final}"; LAPS="${LAPS:-3}"; ARROW="${ARROW:-random}"
D1=81; D2=82; D3=83
REPO="$(cd "$(dirname "$0")/.." && pwd)"
LOG="$HOME/.ros/log"
mkdir -p "$LOG"

export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source "$REPO/jetson/ros_ws/install/setup.bash"
source "$HOME/ros2_unity_ws/install/setup.bash"

COMMON="rviz:=false use_lidar:=true narrow_divider:=true arrow_dir:=$ARROW qualify_laps:=$LAPS mode:=$MODE final_duration_s:=${FINAL_S:-180.0} rear_diag_tof:=${REAR_DIAG_TOF:-false} unity_player:=none race_physics:=true"
# スタート位置 (中心線の弧長) = ライン 1 / 2 / 3
S1=0.187; S2=1.987; S3=3.787
export RACE_POSE_LOG="${RACE_POSE_LOG:-$LOG/race3_pose}"
PIDS=()
cleanup() {
  trap - INT TERM
  echo "停止中..."
  local stop=()
  for d in $D1 $D2 $D3; do
    ROS_DOMAIN_ID=$d timeout 5 ros2 topic pub -1 /run std_msgs/Bool "data: false" >/dev/null 2>&1 &
    stop+=($!)
  done
  wait "${stop[@]}" 2>/dev/null
  # Unity は TERM で正常終了させる (録画中なら mp4 を閉じてから終わる)
  [ -n "${UNITY_PID:-}" ] && kill -TERM "$UNITY_PID" 2>/dev/null
  for _ in $(seq 20); do kill -0 "$UNITY_PID" 2>/dev/null || break; sleep 0.5; done
  ALL=(); for p in "${PIDS[@]}"; do ALL+=($(pstree -p "$p" 2>/dev/null | grep -oE "\([0-9]+\)" | tr -d "()")); done
  kill -INT "${PIDS[@]}" 2>/dev/null
  for _ in $(seq 20); do kill -0 "${PIDS[@]}" 2>/dev/null || break; sleep 0.5; done
  # 自分が起動したプロセスの子孫だけを止める (名前で pkill すると次のレースを巻き込む)
  for p in "${PIDS[@]}"; do kill_tree "$p"; done
  for c in $(pgrep -P $$ 2>/dev/null); do kill_tree "$c"; done
  [ ${#ALL[@]} -gt 0 ] && kill -9 "${ALL[@]}" 2>/dev/null
}
kill_tree() { local c; for c in $(pgrep -P "$1" 2>/dev/null); do kill_tree "$c"; done; kill -9 "$1" 2>/dev/null; }
trap 'cleanup; exit 0' INT TERM

echo "青 (MPPI・カメラ) を起動: ドメイン $D1、ライン 1 (P1)"
ROS_DOMAIN_ID=$D1 ros2 launch minicar_sim sim.launch.py $COMMON profile:=${BLUE_PROFILE:-safe} \
  use_camera:=true camera_backend:=unity use_mppi:=true start_offset_m:=$S1 start_lane:=1 range_sensors:=${BLUE_RANGE:-none} range_flaky:=${FLAKY:-none} range_drop_p:=${DROP_P:-0.0} range_ghost_p:=${GHOST_P:-0.0} ${CAR_SIM_ARGS//+/ } \
  > "$LOG/race3_blue.log" 2>&1 &
PIDS+=($!)
echo "黄 を起動: ドメイン $D2、ライン 2 (P2)"
ROS_DOMAIN_ID=$D2 ros2 launch minicar_sim sim.launch.py $COMMON profile:=${YELLOW_PROFILE:-safe} \
  use_camera:=false camera_backend:=unity use_mppi:=${YELLOW_MPPI:-false} start_offset_m:=$S2 start_lane:=2 range_sensors:=${YELLOW_RANGE:-none} range_flaky:=${FLAKY:-none} range_drop_p:=${DROP_P:-0.0} range_ghost_p:=${GHOST_P:-0.0} ${CAR_SIM_ARGS//+/ } \
  arrow_follow:=true arrow_sign_from_sim:=true \
  > "$LOG/race3_yellow.log" 2>&1 &
PIDS+=($!)
echo "緑 を起動: ドメイン $D3、ライン 3 (P3)"
ROS_DOMAIN_ID=$D3 ros2 launch minicar_sim sim.launch.py $COMMON profile:=${GREEN_PROFILE:-safe} \
  use_camera:=false camera_backend:=unity use_mppi:=${GREEN_MPPI:-false} start_offset_m:=$S3 start_lane:=3 \
  arrow_follow:=true arrow_sign_from_sim:=true \
  > "$LOG/race3_green.log" 2>&1 &
PIDS+=($!)

RELAY="$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_relay.py"
relay() {   # relay <src> <dst> <ログ名> [追加の引数]
  local s=$1 d=$2 n=$3; shift 3
  python3 "$RELAY" --src-domain $s --dst-domain $d "$@" > "$LOG/race3_relay_$n.log" 2>&1 &
  PIDS+=($!)
}
# 姿勢: 各車へ他の 2 台を /sim/rival_state・/sim/rival2_state として (衝突・センサ・Unity の描画)
relay $D2 $D1 y2b; relay $D3 $D1 g2b --dst-topic /sim/rival2_state
relay $D1 $D2 b2y; relay $D3 $D2 g2y --dst-topic /sim/rival2_state
relay $D1 $D3 b2g; relay $D2 $D3 y2g --dst-topic /sim/rival2_state
# 信号を 1 つに: 青の sim の矢印を黄・緑の sim へ
relay $D1 $D2 arrow_y --msg int32 --src-topic /sim/arrow_dir --dst-topic /sim/arrow_master
relay $D1 $D3 arrow_g --msg int32 --src-topic /sim/arrow_dir --dst-topic /sim/arrow_master
# Unity の表示 (青のドメイン): 占有格子と周回数
relay $D2 $D1 grid_y --msg grid --src-topic /fusion/local_map --dst-topic /sim/rival_local_map
relay $D2 $D1 lap_y --msg int32 --src-topic /lap_count --dst-topic /sim/rival_lap_count
relay $D3 $D1 lap_g --msg int32 --src-topic /lap_count --dst-topic /sim/rival2_lap_count

# Unity のゴール表示: 予選は LAPS 周で結果表。決勝は周回数の勝負 (3 分 + 駐車) なので出さない (0)
UNITY_LAPS=$LAPS; [ "$MODE" = final ] && UNITY_LAPS=0
REC_ARGS=()
[ -n "${RECORD:-}" ] && REC_ARGS=(-record "$RECORD" -recordfps "${RECORD_FPS:-30}" -recordwidth "${RECORD_WIDTH:-1280}" -recordfrom "${RECORD_FROM:-countdown}")
"${PLAYER:-$REPO/unity/MinicarSim/Build/MinicarSim.x86_64}" -rosip 127.0.0.1 \
  -owncar "${OWN_CAR-nd}" -rivalcar "${RIVAL_CAR-rx7}" -rival2car "${RIVAL2_CAR-b787}" -ownlabel "BLUE (MPPI)" -rivallabel "YELLOW ($([ "${YELLOW_MPPI:-false}" = true ] && echo MPPI || echo PP))" -rival2label "GREEN ($([ "${GREEN_MPPI:-false}" = true ] && echo MPPI || echo PP))" -laps "$UNITY_LAPS" "${REC_ARGS[@]}" ${UNITY_ARGS:-} \
  -logFile "$LOG/race3_unity.log" &
UNITY_PID=$!
PIDS+=($UNITY_PID)

echo "起動待ち..."
# 準備ができたかは各車のログで見る (✎ 2026-09-28)。以前は ros2 topic list / echo / info で 3 台を順に
# 問い合わせていて、1 回ごとに DDS に参加し直すので、負荷が高いと起動 (約 3 s) からスタートまで 180 s
# かかっていた。/run の購読者がそろうのは race_start.py が待つ (最長 30 s)
ready() {   # ready <ログ> <文字列>...: すべての行が出たら 0
  local f=$1; shift
  for p in "$@"; do grep -aq "$p" "$f" 2>/dev/null || return 1; done
}
T_WAIT=$SECONDS
for c in blue yellow green; do
  until ready "$LOG/race3_$c.log" "BehaviorTreeNode started" "RaceManager started" "CmdArbiter started"; do
    [ $((SECONDS - T_WAIT)) -gt 180 ] && { echo "★$c の車両スタックが起動しない"; break; }
    sleep 0.5
  done
done
# 青は Unity のカメラ画像が流れ始めてから (arrow_detector が矢印を読める状態で) スタート
until ready "$LOG/race3_blue.log" "RegisterPublisher(/camera/image_raw"; do
  [ $((SECONDS - T_WAIT)) -gt 180 ] && { echo "★Unity のカメラ画像が来ない"; break; }
  sleep 0.5
done
echo "起動まで $((SECONDS - T_WAIT)) s"
sleep 2

# BAG=<dir>: 青の自己位置・照合の状態を rosbag に (検証用。sim の真値は ~/.ros/log/race3_pose_81.csv)
if [ -n "${BAG:-}" ]; then
  ROS_DOMAIN_ID=$D1 ros2 bag record -o "$BAG" /fusion/odom /fusion/state /imu/data_raw /behavior/state /route/status > "$LOG/race3_bag.log" 2>&1 &
  PIDS+=($!)
fi
echo "スタート! (カウントダウン 5 秒)"
python3 "$REPO/jetson/ros_ws/src/minicar_sim/scripts/race_start.py" $D1 $D2 $D3

END="予選終了"; [ "$MODE" = final ] && END="決勝終了"
echo "走行中 ($MODE)。Unity の [L] で表示切替。Ctrl-C で終了"
T0=$SECONDS
until { grep -q "$END" "$LOG/race3_blue.log" && grep -q "$END" "$LOG/race3_yellow.log" && grep -q "$END" "$LOG/race3_green.log"; } \
      || [ $((SECONDS - T0)) -gt ${MAX_S:-400} ]; do sleep 1; done

echo ""
echo "=== 結果 ==="
for c in blue:青 yellow:黄 green:緑; do
  printf "%s: " "${c#*:}"; grep -o "=== $END.*" "$LOG/race3_${c%%:*}.log" | head -1 | sed 's/=== //; s/ ===//' || echo "(終了なし)"
  echo
done
sleep 3
cleanup
