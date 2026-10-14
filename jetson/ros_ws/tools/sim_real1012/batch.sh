#!/bin/bash
# usage: batch.sh <tag の頭> <本数> [run.sh の引数...]
# 起動に失敗した回 (周回 0・時間 0。DDS の送信失敗など) は 1 度だけやり直す
D=$(dirname $0); pre=$1; n=$2; shift 2
for i in $(seq 1 $n); do
  for try in 1 2; do
    bash $D/run.sh ${pre}$i 3 150 "$@" > /dev/null 2>&1
    python3 -c "import json,sys;d=json.load(open('$D/res_${pre}$i.json'));sys.exit(0 if d['total_time_s']>0 or d['laps']>0 else 1)" && break
    echo "${pre}$i 起動失敗 (やり直し $try)"
  done
  python3 -c "
import json;d=json.load(open('$D/res_${pre}$i.json'));lt=d['lap_times'];print('${pre}$i','完走' if d['completed'] else '未完','合計 %.2f'%d['total_time_s'],'LAP',' / '.join('%.2f'%(b-a) for a,b in zip([0]+lt,lt)),'壁',d['wall_hits'],'スタック',d['stuck_episodes'],'余裕 %.2f'%d['body_clear_min_m'],'rt',d['rt_factor'])"; done
