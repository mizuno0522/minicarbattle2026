#!/bin/bash
# 別の端末から発進させる (Claude を通さない)。車を置いたらこれを打つだけ。
#   start.sh        今の形 (予選 3 周 か 1 周) で発進
#   start.sh q      予選の形 (3 周、LAP を表示、ゴール後はブレーキで停止) にして発進
#   start.sh 1      1 周してスタート付近で停止 にして発進
#   start.sh q 3    スタート位置を P3 に変えて発進 (1|2|3、スタックは作り直さない)
# SSH が切れても周回は続く (go は置いたあと)。つなぎ直したら follow.sh で表示に戻る・stop.sh で止める。
# 走行中に Ctrl-C で停止 (ブレーキ)。スタックは先に arm.sh <1|2|3> で起動しておく (約 40 秒、1 回だけ)。
S="$(cd "$(dirname "$0")" && pwd)"; cd "$S"
pgrep -f '[r]os2 launch minicar' >/dev/null || { echo "★ 走行スタックが起動していない → bash $S/arm.sh <1|2|3>"; exit 1; }
pgrep -f '[r]un_watch.py' >/dev/null || { echo "★ 発進待ちの監視が動いていない → bash $S/arm.sh <1|2|3>"; exit 1; }
ip -br addr show enP8p1s0 | grep -q ' UP ' || { echo "★ LiDAR の有線リンクが切れている (LAN ケーブル・12V 電源)"; exit 1; }
[ -e /dev/ttyUSB0 ] || { echo "★ Nano の USB (/dev/ttyUSB0) が無い"; exit 1; }
case "$1" in q) touch qualify;; 1) rm -f qualify;; esac
# 2 つ目の引数でスタート位置を変える (スタックは作り直さない): start.sh q 3
if [ -n "$2" ]; then
  case "$2" in 1) X=2.50;; 2) X=4.30;; 3) X=6.10;; *) echo "★ スタート位置は 1|2|3"; exit 1;; esac
  source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source /home/jetson/ros_ws/scratchpad/realcar_run/car_env.sh; export PYTHONNOUSERSITE=1
  timeout 6 ros2 param get /odometry_node start_live 2>/dev/null | grep -q True || { echo "★ いまのスタックはスタート位置の切替に未対応 (起動が古い)。このまま P の変更なしで出すか、arm.sh $2 で起動し直す"; exit 1; }
  python3 "$S/tune.py" odometry_node.start_x=$X | grep -q "★" && { echo "★ スタート位置を変えられなかった (スタックが古い → arm.sh $2 で起動し直す)"; exit 1; }
  echo "スタート位置 P$2 (x $X)"
fi
rm -f go.stop half
echo "発進: $([ -e qualify ] && echo '予選 3 周' || echo '1 周')  $(cat tune_state.json 2>/dev/null)   (Ctrl-C で停止)"
L0=$(wc -l < armed.log)
trap 'touch go.stop; echo " → 停止を指令 (ブレーキ)"' INT
touch go
n=0
while [ $n -lt 2600 ]; do
  L1=$(wc -l < armed.log)
  if [ "$L1" -gt "$L0" ]; then
    sed -n "$((L0+1)),${L1}p" armed.log | grep -v '^待機'
    sed -n "$((L0+1)),${L1}p" armed.log | grep -q '^停止' && break
    L0=$L1
  fi
  n=$((n+1)); sleep 0.1
done
