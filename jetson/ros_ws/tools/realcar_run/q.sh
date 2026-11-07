#!/bin/bash
# 11/8 予選の段取りを 1 コマンドずつに (2026-11-07 夜作成)。経路は外周 outer_u2 固定 (11/7 夜に outer_u から変更)。
#   bash q.sh prep [P]   起動 (VMAX 1.0・outer_u2・P1 既定)。コースの外で。待機になるまで待って v_max を確かめる
#   bash q.sh check      コースに置いた直後の静止確認 (course_check.sh、車は動かない)
#   bash q.sh 1          段 1 (1.0 m/s) で 1 周 → スタート付近で停止
#   bash q.sh 1q         段 1 で 3 周 (予選の形)
#   bash q.sh 2          段 2 (2.0 m/s) で 3 周   … 直前の 3 周が段 1 で 復帰 0 のときだけ
#   bash q.sh 3          段 3 (3.0 m/s) で 3 周   … 直前の 3 周が段 2 で 復帰 0 のときだけ
#   bash q.sh st         いまの段・待機か・これまでの結果
#   bash q.sh stop       止める (ブレーキ)。SSH が切れたあとでも
# 段の条件を外すときだけ F=1 を前に付ける (例: F=1 bash q.sh 2)。走行中は Ctrl-C で停止。
# DRY=1 を付けると発進の直前 (速度の変更・段の条件の確認) までやって go は出さない (例: DRY=1 bash q.sh 2)
# 結果は q_results.log に 1 本 1 行 (時刻・段・周・合計・復帰の回数・停止の理由)。
S="$(cd "$(dirname "$0")" && pwd)"; cd "$S"
RES=$S/q_results.log
ROUTE_Q=outer_u2   # ✎ 11/7 夜: 北東の角を R≈1 m (outer_u は車の舵の上限を超える、なぜ 5 回)。実機未走行 → 段 1 で 1 本通す
# ✎ 11/7 夜 sim の真因の対策 (なぜ 5 回、minicar-sim-qualify-rootcause-1107、実機は未走行)。NOFIX=1 で従来の構成で起動する
#   CAR_GAIN/CAR_OFF: 「スロットル → 速さ」を 1 つの式 12×(thr−0.060) (実機 10/29 の定常) から、速度制御の見込みと見積もり (esc) の両方に出す
#     (従来は 10×(thr−0.075) と 9.0×(thr−0.045) が別々で、sim では目標の 1.5 倍で走った。実機が 10× なら遅くなる側)
#   TILT=0.7: 傾きフィルタ (会場の q.sh check で前下がりが違えば TILT=<度> bash q.sh prep で起動し直す) (ビームが壁の下端より低くなる距離より先の点を捨てる、11/7 実測の前下がり)
#   match_along_min_gain: 通路で前後が決まらないときは横だけ直す (全設定で 0 = 無効だった)
#   融合の窓の速さの植木算 (+3.3%) はコードで直した (起動の引数は要らない)
QFIX="match_along_min_gain:=0.0005 obs_match_gain:=0.0"   # obs_match_gain: 照合の前後の補正を速さへ返さない (11/8 1:45、なぜ 5 回)
declare -A VSTEP=([1]=1.0 [1q]=1.0 [2]=2.0 [3]=3.0)

env_ros() { source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source $S/car_env.sh >/dev/null 2>&1; export PYTHONNOUSERSITE=1; }
alive() { pgrep -f '[r]os2 launch minicar' >/dev/null && pgrep -f '[r]un_watch.py' >/dev/null; }
waiting() { [ "$(grep -v '^ *$' armed.log | tail -1)" = "待機 (go ファイルで発進)" ]; }
cur_v() { python3 -c "import json;print(json.load(open('$S/tune_state.json')).get('v',''))" 2>/dev/null; }
launch_v() { grep -m1 -o "'v_max': '[0-9.]*'\|v_max: [0-9.]*\|v_max:=[0-9.]*" race_run.log | grep -o '[0-9.]*$'; }

case "$1" in
prep)
  P=${2:-1}
  [ -e /dev/ttyUSB0 ] || { echo "★ Nano の USB (/dev/ttyUSB0) が無い"; exit 1; }
  ip -br addr show enP8p1s0 | grep -q ' UP ' || { echo "★ LiDAR の有線リンクが切れている (LAN ケーブル・12V 電源)"; exit 1; }
  pgrep -x tegrastats >/dev/null || { mkdir -p ~/ros_ws/scratchpad/crashwatch; nohup tegrastats --interval 10000 --logfile ~/ros_ws/scratchpad/crashwatch/tegrastats_$(date +%m%d).log >/dev/null 2>&1 & echo "tegrastats の記録を始めた"; }
  rm -f go go.stop tune_state.json
  L0=$(wc -l < armed.log)
  if [ "${NOFIX:-0}" = 1 ]; then VMAX=1.0 ROUTE=$ROUTE_Q bash arm.sh "$P" || { echo "★ 起動できなかった"; exit 1; }
  else TILT=${TILT:-0.7} CAR_GAIN=12.0 CAR_OFF=0.060 VMAX=1.0 ROUTE=$ROUTE_Q bash arm.sh "$P" $QFIX || { echo "★ 起動できなかった"; exit 1; }; fi
  echo -n "待機になるまで待つ "
  for i in $(seq 90); do
    sleep 1; echo -n .
    if [ "$(wc -l < armed.log)" -gt "$L0" ] && waiting; then break; fi
  done; echo
  waiting || { echo "★ 90 秒で待機にならない。tail $S/armed.log と $S/race_run.log を見る"; tail -5 armed.log; exit 1; }
  # 「待機」は run_watch が先に出す。走れるのは MPPI が健全 (true) を出してから (起動から 20〜40 秒)
  env_ros; echo -n "MPPI の健全を待つ "
  ok=0; for i in $(seq 12); do
    timeout 8 ros2 topic echo --once /mppi/healthy 2>/dev/null | grep -q 'data: true' && { ok=1; break; }; echo -n .
  done; echo
  [ $ok = 1 ] || { echo "★ 100 秒たっても MPPI が健全にならない。走らせない (tail $S/race_run.log)"; exit 1; }
  LV=$(launch_v)
  [ "$LV" = "1.0" ] || { echo "★ 起動の v_max が 1.0 でない (race_run.log: '$LV')。走らせない → bash q.sh prep で起動し直す"; exit 1; }
  if [ "${NOFIX:-0}" != 1 ]; then
    grep -q "式 esc、esc 傾き 12.0" race_run.log || { echo "★ ブリッジの見積もりが esc 12.0 になっていない (race_run.log)。走らせない"; exit 1; }
    pgrep -f '[s]can_tilt_filter.py' >/dev/null || { echo "★ 傾きフィルタが動いていない (filter.log)。/scan が出ないので走らせない"; tail -3 filter.log; exit 1; }
    grep -q "壁ではありえない距離" filter.log || { echo "★ 傾きフィルタが /scan_raw を受けていない (filter.log)"; tail -3 filter.log; exit 1; }
    echo "傾きフィルタ: $(grep -m1 '壁ではありえない距離' filter.log | sed 's/.*]: //')"
  fi
  echo "OK: 待機・起動の v_max 1.0・経路 $ROUTE_Q・P$P・$([ "${NOFIX:-0}" = 1 ] && echo 従来の構成 || echo '11/7 の対策入り')。次: 車を P$P に置いて bash q.sh check"
  ;;
check)
  alive || { echo "★ 走行スタックが無い → bash q.sh prep"; exit 1; }
  bash course_check.sh
  echo "OK なら次: bash q.sh 1 (段 1 で 1 周)"
  ;;
1|1q|2|3)
  ST=$1; V=${VSTEP[$ST]}
  alive || { echo "★ 走行スタックが無い → bash q.sh prep"; exit 1; }
  waiting || { echo "★ 待機ではない (走行中か go が残っている)。armed.log の最後:"; tail -2 armed.log; exit 1; }
  if [ "$ST" = 2 ] || [ "$ST" = 3 ]; then
    NEED=$([ "$ST" = 2 ] && echo 1.0 || echo 2.0)
    LAST=$(grep -v '^#' "$RES" 2>/dev/null | tail -1)
    # 列: 時刻 段v 形 周数 合計 復帰
    read -r _ LV LF LN _ LR _ <<< "$LAST"
    if [ "${F:-0}" != 1 ] && ! { [ "$LV" = "v$NEED" ] || [ "$LV" = "v$V" ]; } ; then
      echo "★ 直前の結果が段 $([ "$ST" = 2 ] && echo 1 || echo 2) (v$NEED) ではない: '${LAST:-なし}'。段を飛ばさない (外すなら F=1)"; exit 1; fi
    if [ "${F:-0}" != 1 ] && ! { [ "$LF" = 3周 ] && [ "$LN" = 3 ] && [ "$LR" = 復帰0 ]; }; then
      echo "★ 直前の本が 3 周 復帰 0 ではない: '$LAST'。同じ段をもう 1 本か 1 つ下へ (外すなら F=1)"; exit 1; fi
  fi
  env_ros
  OUT=$(python3 tune.py v=$V 2>&1); echo "$OUT" | tail -3
  echo "$OUT" | grep -q '★' && { echo "★ 速度を $V に変えられなかった。走らせない"; exit 1; }
  [ "$(cur_v)" = "$V" ] || [ "$(cur_v)" = "${V%.0}" ] || { echo "★ tune_state.json が v=$V になっていない ($(cur_v))。走らせない"; exit 1; }
  [ "${DRY:-0}" = 1 ] && { echo "DRY: 段 $ST・v $V・$([ "$ST" = 1 ] && echo 1 周 || echo 3 周) で発進できる状態 (go は出していない)"; exit 0; }
  L0=$(wc -l < armed.log); R0=$(wc -l < race_run.log)
  # 復帰が始まったらすぐ 1 行出す (この q.sh が終わると tail も終わる)
  tail -n0 -F race_run.log --pid=$$ 2>/dev/null | grep --line-buffered 'recovery: ACTIVE' | while read -r _; do echo "  ★ 復帰 (後退) が始まった $(date +%H:%M:%S)"; done &
  if [ "$ST" = 1 ]; then bash start.sh 1; FORM=1周; else bash start.sh q; FORM=3周; fi
  sleep 0.5
  # 結果を 1 行に (この本の armed.log の行だけを見る)
  BLK=$(sed -n "$((L0+1)),\$p" armed.log)
  NL=$(echo "$BLK" | grep -c '★ LAP')
  # 復帰の回数: recovery_controller の ACTIVE の行 (取りこぼしなし) と 2 秒おきの表示の多い方
  NR1=$(sed -n "$((R0+1)),\$p" race_run.log | grep -c 'recovery: ACTIVE')
  NR2=$(echo "$BLK" | awk '{c=$(NF-2)} (c=="recovery"||c=="turnaround")&&p!="recovery"&&p!="turnaround"{n++} {p=c} END{print n+0}')
  NR=$(( NR1 > NR2 ? NR1 : NR2 ))
  WHY=$(echo "$BLK" | grep '^停止' | tail -1)
  TOT=$(echo "$WHY" | grep -o '合計 [0-9.]*' | grep -o '[0-9.]*'); LAPS=$(echo "$BLK" | grep -o 'LAP [0-9]*: [0-9.]*' | awk '{printf "%s/",$3}')
  printf '%s v%s %s %s %s 復帰%s  LAP %s  %s\n' "$(date +%H:%M:%S)" "$V" "$FORM" "$NL" "${TOT:--}" "$NR" "${LAPS%/}" "$WHY" >> "$RES"
  echo "== 結果: $(tail -1 "$RES")"
  if echo "$WHY" | grep -q '停止ファイル'; then echo "手で止めた (Ctrl-C / q.sh stop)。段の判定には使わない → 同じ段をもう 1 本"
  elif [ "$NR" = 0 ] && { [ "$ST" = 1 ] && [ "$NL" -ge 1 ] || [ "$NL" = 3 ]; }; then
    case $ST in 1) echo "次: P に戻して bash q.sh 1q";; 1q) echo "次: P に戻して bash q.sh 2";; 2) echo "次: もう 1 本 bash q.sh 2 か、予選 2 本目以降で bash q.sh 3";; 3) echo "段 3 が通った。崩れるまでこの段";; esac
  else echo "★ 崩れた (周 $NL・復帰 $NR)。この段は使わない。1 つ下の段で"; fi
  ;;
st)
  alive && echo "スタック: 動作中 ($(waiting && echo 待機 || echo '★ 待機ではない'))" || echo "スタック: ★ 無い (bash q.sh prep)"
  echo "起動の v_max: $(launch_v)  いまの段の v: $(cur_v || true)"
  echo "== これまでの結果 ($RES)"; tail -8 "$RES" 2>/dev/null || echo "(まだ無い)"
  ;;
stop) bash stop.sh;;
*) sed -n 2,13p "$0";;
esac
