#!/bin/bash
# このワークスペース (minicarbattle2026) の sim・車両スタックのプロセスの PID だけを出す。
#   kill -9 $(tools/own_stack_pids.sh)
# 同じ PC の別のワークスペース (~/jetracer/jetracer_sim など) にも同じ名前のパッケージ (minicar_sim の vehicle_sim、
# ros2 launch minicar_sim ...) があり、名前だけの pgrep -f では向こうの sim まで殺していた (✎ 2026-10-05)。
# コマンド行か環境 (AMENT_PREFIX_PATH) にこのワークスペースのパスがあるものだけを選ぶ
# (ros2 launch はコマンド行にパスが載らないので環境で見る)。
WS=$(cd "$(dirname "$0")/.." && pwd)
PAT=${1:-'lib/[m]inicar|bin/ros2 launch [m]inicar|[s]rc/minicar_[a-z]*/scripts/.*\.py|[v]ehicle_sim|[l]aunch minicar_sim'}
for p in $(pgrep -f "$PAT"); do
  [ "$p" = "$$" ] && continue
  if tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | grep -qF "$WS" \
     || tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -q "^AMENT_PREFIX_PATH=.*$WS"; then
    echo "$p"
  fi
done
exit 0
