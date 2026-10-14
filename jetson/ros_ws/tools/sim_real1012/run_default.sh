#!/bin/bash
# 既定の sim (vehicle m05、車輪速あり) が今日の変更で壊れていないかの確認。usage: run_default.sh <tag> [launch 引数...]
WS=/home/jetson/ros_ws; D=$WS/scratchpad/sim_real1012; tag=$1; shift
source /opt/ros/humble/setup.bash; source $WS/install/setup.bash; export PYTHONNOUSERSITE=1
[ "${DDS_LO:-1}" = 1 ] && export CYCLONEDDS_URI=file://$D/cyclonedds_lo.xml   # 無線 LAN が切れても止まらない
p=$($WS/tools/own_stack_pids.sh); [ -n "$p" ] && kill -9 $p; sleep 2
ros2 launch minicar_sim sim.launch.py rviz:=false fusion:=true qualify_laps:=99 use_lidar:=true "$@" > $D/launch_$tag.log 2>&1 &
sleep 14
for i in 1 2; do timeout 30 ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool 'data: true' >/dev/null 2>&1; sleep 1; done
extra=""; case " $* " in *"use_shortcut:=false"*) extra="--no-shortcut";; esac
timeout -k 10 240 python3 $WS/src/minicar_sim/scripts/bench_eval.py --laps 3 --timeout 150 $extra --out $D/res_$tag.json > $D/eval_$tag.log 2>&1
p=$($WS/tools/own_stack_pids.sh); [ -n "$p" ] && kill -9 $p
python3 -c "
import json;d=json.load(open('$D/res_$tag.json'));lt=d['lap_times'];print('$tag','完走' if d['completed'] else '未完','合計 %.2f'%d['total_time_s'],'LAP',' / '.join('%.2f'%(b-a) for a,b in zip([0]+lt,lt)),'壁',d['wall_hits'],'スタック',d['stuck_episodes'],'rt',d['rt_factor'])"
