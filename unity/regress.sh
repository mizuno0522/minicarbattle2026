#!/bin/bash
# 回帰の固定の場面を PC だけで流す (青 = MPPI の車両スタックも PC、相手はゴースト、3 周の予選)。
#   ./unity/regress.sh [attack|safe|both] [場面 ...]      既定: both、全部の場面
#   場面: solo  単独 (相手なし)
#         slow  遅い先行車 (ゴーストを 0.5 倍で。動画の分析の課題 1: 後ろで止まらず抜けるか)
#         static トンネル出口の止まった車 (課題 2: 横を速さを保って通れるか)
#         gB    ゴースト B (同じ速さの先行車)   gB12  ゴースト B の 1.2 倍 (後ろから追われる)
#         nb    ⑤狭い道の北の車線を止まった車がふさぐ (下がって南へ入り直すか)
#         sn / sl  前を走る車が 2 周目に⑤の入口 / L1 の途中で急に止まる (事故で止まった車の代わり。追突しないか)
#         oc    向かってくる車 (記録を逆に再生した逆走のゴースト。3 周ずっと全速で逆走するので厳しすぎる)
#         ocs   2 周目の L1 で前から 4 s だけ逆走してきて 3 s 止まり、消える (押されて逆を向いた車が向きを戻すまでの代わり)
#         fsn / fsl  0.7 倍の前の車の真後ろについて走っている最中に、前の車が急に止まる (⑤の入口 / 左の縦の区間)
#         fbn / fbl  同じ所で前の車が止まり、来た道を 0.8 m 下がってくる (脱出の後退の代わり)
#         nec   2 周目、右上の角の出口に止まった車 (7 s で消える。見通しの悪い角の先の詰まりに追突しないか)
#         nec2  右上の角の入口に 2 台が固まって止まる (2 台が 1 つの大きな塊に見えても気づくか)
#         nbb   nb に加えて、入り直しで下がる先 (斜め後ろ) にもう 1 台止まった車 (後ろの見え方・後退の判断の検証)
#   LIDAR=a1m8 で今の車 (A1M8・超音波 ToF なし) の構成 (unity/lidar_model.sh)
#   STACK_CAM='use_camera:=true opponent_cam:=true' でカメラの他車検出も起動 (/camera_debug/opponent_info、検証用)
#   結果: $OUT (既定 ~/.ros/log/regress/<日時>/) の summary.txt。1 本 1〜2 分。
#   ✎ 2026-09-29: scratchpad の lrun.sh / batch_*.sh を固定のツールにした。
#   指標: 3 周のタイム (単独との差 = 1 回のやり取りあたりの損失)、自動復帰・接触の回数、真値の周回との一致、逆走
REPO=$(cd "$(dirname "$0")/.." && pwd)
source "$REPO/unity/lidar_model.sh"   # LIDAR=ust|a1m8 (race_ghost.sh にも引き継ぐ。車側の引数 LIDAR_STACK_ARGS はここで渡す)
PROFILES=${1:-both}; shift
[ "$PROFILES" = both ] && PROFILES="attack safe"
SCNS=${*:-solo slow static gB gB12 nb}
OUT=${OUT:-$HOME/.ros/log/regress/$(date +%Y%m%d_%H%M)}; mkdir -p "$OUT"
G=$REPO/unity/ghosts; SC=$REPO/unity/scenarios
export PYTHONNOUSERSITE=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0 \
  CYCLONEDDS_URI=${CYCLONEDDS_URI:-file://$SC/cyclonedds-local.xml} DISPLAY=${DISPLAY:-:0}
pat='unity/race|install/minicar|MinicarSim\.x86_64 -rosip|ghost_replay|default_server|vehicle_stack'

one() {  # one <名前> <profile> <ゴースト> <倍率>
  local N=$1 P=$2 GH=$3 RATE=$4 O=$OUT/$1; mkdir -p "$O"
  # 前の sim が残っていないか (ドメイン 81 のものだけ。同じ PC で別の検証が別のドメインで sim を動かしていても止めない)
  local left=0 q
  for q in $(ps -eo pid,args | grep -E "$pat" | grep -v grep | awk '{print $1}'); do
    tr '\0' '\n' < /proc/$q/environ 2>/dev/null | grep -qx 'ROS_DOMAIN_ID=81' && { left=1; ps -o pid=,args= -p $q | cut -c1-120; }
  done
  [ "$left" != 0 ] && { echo "★$N: 前の sim が残っている。止める"; exit 1; }
  rm -f ~/.ros/log/race2_blue.log ~/.ros/log/race2_pose_*.csv
  (cd "$REPO" && GHOST_RATE=$RATE GHOST_CSV=$GH GHOST2_CSV=${GH2:-} BLUE_AHEAD_M=3.787 UNITY_ARGS="-screen-width 1280 -screen-height 720 -screen-fullscreen 0" \
    exec setsid bash unity/race_ghost.sh 3) > "$O/host.log" 2>&1 &
  local HP=$! S=$SECONDS
  until grep -q "Jetson の車両スタック" "$O/host.log" 2>/dev/null || [ $((SECONDS-S)) -gt 60 ]; do sleep 2; done
  ( source /opt/ros/humble/setup.bash; source "$REPO/jetson/ros_ws/install/setup.bash"; export ROS_DOMAIN_ID=81
    exec setsid ros2 launch minicar_sim vehicle_stack.launch.py ${STACK_CAM:-use_camera:=false} use_mppi:=true profile:=$P \
      start_offset_m:=3.787 start_lateral_m:=0.0 $LIDAR_STACK_ARGS ) > "$O/stack.log" 2>&1 &
  local SPID=$!; S=$SECONDS
  until grep -q "=== 結果 ===" "$O/host.log" || grep -q "予選終了" "$O/stack.log" || [ $((SECONDS-S)) -gt 900 ]; do sleep 3; done; sleep 2
  cp ~/.ros/log/race2_blue.log ~/.ros/log/race2_pose_81.csv "$O/" 2>/dev/null
  kill -TERM $HP 2>/dev/null; kill -INT -$SPID 2>/dev/null; S=$SECONDS
  while (kill -0 $HP || kill -0 $SPID) 2>/dev/null && [ $((SECONDS-S)) -lt 40 ]; do sleep 1; done
  kill -KILL -$SPID 2>/dev/null; sleep 1
  (cd "$REPO" && git checkout -- unity/MinicarSim/Assets/Scenes/Minicar.unity 2>/dev/null)
  python3 "$REPO/unity/regress_sum.py" "$O" | tee -a "$OUT/summary.txt"
}

for P in $PROFILES; do for s in $SCNS; do
  case $s in
    solo)   one ${P}_solo   $P $SC/none.csv 1.0 ;;
    slow)   one ${P}_slow   $P $G/yellow_mppi_safe_line2_solo.csv 0.5 ;;
    static) one ${P}_static $P $SC/static_tunnel_exit.csv 1.0 ;;
    gB)     one ${P}_gB     $P $G/yellow_mppi_safe_line2_solo.csv 1.0 ;;
    gB12)   one ${P}_gB12   $P $G/yellow_mppi_safe_line2_solo.csv 1.2 ;;
    nb)     one ${P}_nb     $P $SC/block_narrow_north.csv 1.0 ;;
    sn)     one ${P}_sn     $P $SC/stop_narrow.csv 1.0 ;;
    sl)     one ${P}_sl     $P $SC/stop_l1.csv 1.0 ;;
    oc)     one ${P}_oc     $P $SC/oncoming.csv 1.0 ;;
    ocs)    one ${P}_ocs    $P $SC/oncoming_short_${P}.csv 1.0 ;;   # 2 周目の L1 で 4 s だけ逆走して 3 s 止まり、消える
    probe)  one ${P}_probe  $P $G/yellow_mppi_safe_line2_solo.csv ${PROBE_RATE:-0.9} ;;
    fsn)    one ${P}_fsn    $P $SC/follow_stop_narrow.csv 0.7 ;;
    fsl)    one ${P}_fsl    $P $SC/follow_stop_left.csv 0.7 ;;
    fbn)    one ${P}_fbn    $P $SC/follow_back_narrow.csv 0.7 ;;
    fbl)    one ${P}_fbl    $P $SC/follow_back_left.csv 0.7 ;;
    nec)    one ${P}_nec    $P $SC/stop_ne_corner_${P}.csv 1.0 ;;   # 角の出口で詰まった車 (3 台戦の強い追突の多く)
    nec2)   GH2=$SC/stop_ne_pair_b_${P}.csv one ${P}_nec2 $P $SC/stop_ne_pair_a_${P}.csv 1.0 ;;   # 角の入口で固まった 2 台 (val7 の追突)
    nbb)    GH2=$SC/behind_narrow.csv one ${P}_nbb $P $SC/block_narrow_north.csv 1.0 ;;   # ⑤をふさがれ、入り直しで下がる先の斜め後ろにも車
    *) echo "★知らない場面 $s" ;;
  esac
done; done
echo "まとめ: $OUT/summary.txt"
