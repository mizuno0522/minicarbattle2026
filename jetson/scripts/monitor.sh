#!/bin/bash
# 走行状態の監視 (別ターミナルで実行)
echo "=== 監視するトピックを選択 ==="
echo "  1) 行動状態     /behavior/state"
echo "  2) BT ツリー    /behavior/tree_ascii"
echo "  3) 区間推定     /zone_state"
echo "  4) レース状況   /race/summary"
echo "  5) 車両状態     /vehicle_status"
echo "  6) 路面状態     /surface_state"
read -rp "番号: " n
case "$n" in
  1) ros2 topic echo /behavior/state ;;
  2) ros2 topic echo /behavior/tree_ascii ;;
  3) ros2 topic echo /zone_state ;;
  4) ros2 topic echo /race/summary ;;
  5) ros2 topic echo /vehicle_status ;;
  6) ros2 topic echo /surface_state ;;
  *) echo "不正な入力" ;;
esac
