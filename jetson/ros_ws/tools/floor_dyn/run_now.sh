#!/bin/bash
# 今の台 (h 0.08・前下がり 0.93°・右下がり 0.6°) で各方式を比べる
cd "$(dirname "$0")"
export TRUE_H=0.08 TRUE_PITCH=0.93 TRUE_ROLL=${TRUE_ROLL:-0.6}
run() { echo "=== $*"; python3 test_scan_floor_filter.py "$@" 2>&1 | grep -E "真の|床を当て|走路の中|壁の点|判定"; }
for PA in 1.0 2.5; do
  run --none --pitch-amp $PA
  run --local --pitch-amp $PA
  run --static --pitch-amp $PA
  run --pitch-amp $PA
  run --pitch-amp $PA --pose-err 0.2
  run --pitch-amp $PA --no-map
  FILT_A=1.55 FILT_B=-0.66 FILT_H=0.10 run --pitch-amp $PA
  FILT_A=1.55 FILT_B=-0.66 FILT_H=0.10 run --pitch-amp $PA --no-map
done
