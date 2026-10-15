#!/bin/bash
# SSH が切れたあと、つなぎ直して走行の表示に戻る (発進はしない)。Ctrl-C で停止を指令する
S="$(cd "$(dirname "$0")" && pwd)"
trap 'touch $S/go.stop; echo " → 停止を指令 (ブレーキ)"; exit 0' INT
tail -n 5 -f $S/armed.log | grep --line-buffered -v '^待機'
