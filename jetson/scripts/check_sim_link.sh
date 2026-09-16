#!/bin/bash
# 分割 sim の接続点検 (sim_link_env.sh を source したターミナルで、
# 両側を起動してから Jetson 側で実行する)。
#
# 見るもの:
#   1. PC に届くか (ping の往復時間)
#   2. 時計のずれ (chrony)。鮮度判定 max_age_map_s 0.20 s に効く
#   3. PC → Jetson のセンサ系トピックのレート
#   4. Jetson → PC の /actuator_cmd が PC 側に届いているか (vehicle_sim が購読者か)

PEER="${1:-192.168.0.20}"
ng=0

if [ -z "$FASTRTPS_DEFAULT_PROFILES_FILE" ]; then
  echo "★sim_link_env.sh が source されていません"; exit 1
fi

echo "=== 1. 疎通 ($PEER) ==="
if ping -c 5 -i 0.2 -W 1 "$PEER" | tail -2; then :; else echo "  ★到達できません"; ng=1; fi

echo ""
echo "=== 2. 時計のずれ (chrony) ==="
if command -v chronyc >/dev/null; then
  chronyc tracking | grep -E "Reference ID|System time|Leap status"
  off=$(chronyc tracking | awk '/System time/ {print $4}')
  # 5 ms を超えるずれは鮮度判定の余裕を食う
  if [ -n "$off" ] && awk "BEGIN{exit !($off > 0.005)}"; then
    echo "  ★ずれ ${off} s (> 5 ms)。chronyc sources で PC を掴んでいるか確認"; ng=1
  fi
else
  echo "  ★chrony がありません (docs/sim_split.md の時刻同期)"; ng=1
fi

echo ""
echo "=== 3. PC → Jetson (5 秒ずつ) ==="
for t in /odom /imu/yaw /sensors/tof_left /scan; do
  r=$(timeout 6 ros2 topic hz "$t" 2>/dev/null | awk '/average rate/ {v=$3} END {print v}')
  printf "  %-22s %s\n" "$t" "${r:-★受信なし (/scan は use_lidar:=true のときだけ)}"
done

echo ""
echo "=== 4. Jetson → PC ==="
ros2 topic info /actuator_cmd -v 2>/dev/null | grep -E "Node name|Endpoint type" | paste - - \
  | sed 's/^/  /'
ros2 topic info /actuator_cmd -v 2>/dev/null | grep -q "vehicle_sim" \
  || { echo "  ★vehicle_sim が /actuator_cmd の購読者に見えません"; ng=1; }

echo ""
[ "$ng" -eq 0 ] && echo "=== 判定: 問題なし ===" || echo "=== 判定: ★の項目を直すこと ==="
exit $ng
