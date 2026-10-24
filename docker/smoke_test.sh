#!/bin/bash
# コンテナの中で sim を 1 本走らせ、周回が成立するかだけを見る (GUI なし)。
# 環境が組めているかの確認用で、走りの良し悪しは見ない。
#
#   docker compose run --rm sim ./docker/smoke_test.sh [周回数(既定 1)]
#
# (set -u は ROS の setup.bash が未定義変数を参照するので使わない)
LAPS="${1:-1}"
TIMEOUT_START="${TIMEOUT_START:-180}"   # 車両スタックが起動するまでの上限 (秒)
TIMEOUT_RUN="${TIMEOUT_RUN:-600}"       # 走り終わるまでの上限 (秒)

export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
if [ ! -f /ws/jetson/ros_ws/install/setup.bash ]; then
  echo "★ ワークスペースが未ビルド。先に ./jetson/scripts/build.sh を実行してください" >&2
  exit 1
fi
source /ws/jetson/ros_ws/install/setup.bash

LOG=/tmp/smoke_sim.log
cleanup() {
  trap - INT TERM
  kill -INT "$LPID" 2>/dev/null
  for _ in $(seq 20); do kill -0 "$LPID" 2>/dev/null || break; sleep 0.5; done
  kill -9 "$LPID" 2>/dev/null
}
trap 'cleanup; exit 130' INT TERM

echo "sim を起動 (予選 $LAPS 周・LiDAR あり・GUI なし)"
ros2 launch minicar_sim sim.launch.py \
  mode:=qualify use_lidar:=true rviz:=false qualify_laps:="$LAPS" > "$LOG" 2>&1 &
LPID=$!

ready() {   # ready <ログ> <文字列>...: すべての行が出たら 0
  local f=$1; shift
  for p in "$@"; do grep -aq "$p" "$f" 2>/dev/null || return 1; done
}

T0=$SECONDS
until ready "$LOG" "BehaviorTreeNode started" "RaceManager started" "CmdArbiter started"; do
  if ! kill -0 "$LPID" 2>/dev/null; then
    echo "★ launch が落ちました。最後の 40 行:" >&2; tail -40 "$LOG" >&2; exit 1
  fi
  if [ $((SECONDS - T0)) -gt "$TIMEOUT_START" ]; then
    echo "★ 車両スタックが ${TIMEOUT_START}s で起動しません。最後の 40 行:" >&2; tail -40 "$LOG" >&2
    cleanup; exit 1
  fi
  sleep 0.5
done
echo "  車両スタック起動 ($((SECONDS - T0))s)"

# /run の購読者 (race_manager・BT・cmd_arbiter) がそろう前に送ると取りこぼす
timeout 60 bash -c \
  'until [ "$(ros2 topic info /run 2>/dev/null | sed -n "s/Subscription count: //p")" -ge 3 ] 2>/dev/null; do sleep 1; done'
echo "スタート"
ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true" >/dev/null 2>&1

T1=$SECONDS
until grep -aq "予選終了" "$LOG"; do
  if ! kill -0 "$LPID" 2>/dev/null; then
    echo "★ 走行中に launch が落ちました。最後の 40 行:" >&2; tail -40 "$LOG" >&2; exit 1
  fi
  if [ $((SECONDS - T1)) -gt "$TIMEOUT_RUN" ]; then
    echo "★ ${TIMEOUT_RUN}s 走っても終わりません。LAP の記録:" >&2
    grep -aE "LAP [0-9]+ 完了" "$LOG" >&2; cleanup; exit 1
  fi
  sleep 1
done

echo ""
echo "=== 結果 ==="
grep -aE "LAP [0-9]+ 完了" "$LOG" | sed 's/.*\] //'
grep -a "予選終了" "$LOG" | sed 's/.*\] //'
echo ""
echo "ログ全文はコンテナ内の $LOG"
cleanup
