#!/bin/bash
# 走行中の車を止める (ブレーキ)。SSH が切れて start.sh の Ctrl-C が効かなくなったら、つなぎ直してこれを打つ
touch "$(cd "$(dirname "$0")" && pwd)/go.stop"; echo "停止を指令した"
