#!/bin/bash
# 11/8: 最終構成の段 3 を 3 本、RViz の画面を録画しながら走らせる (検証の後。録画の負荷が結果に入らないよう検証とは別)
D=/home/jetson/ros_ws/scratchpad/sim_real1012; V=/home/jetson/ros_ws/scratchpad/videos
export ROS_DOMAIN_ID=61 FARGS='-p enable:=true -p pitch_deg:=0.7 -p roll_deg:=0.0 -p height_m:=0.08'
SPD='real_fwd_gain:=12.0 real_fwd_offset:=0.060 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.060'
TILT='lidar_height_m:=0.08 lidar_pitch_deg:=0.7 lidar_roll_deg:=0.0 lidar_pitch_per_decel_deg:=0.2 lidar_vib_deg:=0.25'
EXTRA='ff_gain:=0.0833 ff_offset:=0.060 rpm_model_kind:=esc rpm_model_esc_gain:=12.0 match_along_min_gain:=0.0005 obs_spin_max_s:=0.0 obs_min_ratio_nowheel:=0.0 lap_length_m:=38.693 wheel_speed_window_s:=0.0 obs_match_gain:=0.0'
WS=/home/jetson/ros_ws/scratchpad/videos/winstack.py
RW=$(DISPLAY=:0 xwininfo -root -tree | grep 'sim.rviz.*RViz"' | awk '{print $1}' | head -1)
# RViz 以外の見えている窓 (ターミナル・ファイル・ブラウザ) をすべて後ろへ (録画に重ならないように)
TWS=$(DISPLAY=:0 xwininfo -root -children | grep -E 'gnome-terminal-server|org.gnome.Nautilus|firefox|Firefox|code' | grep -v '10x10\|1x1' | awk '{print $1}')
for w in $TWS; do DISPLAY=:0 python3 $WS iconify $w; done; [ -n "$RW" ] && DISPLAY=:0 python3 $WS raise $RW
TW=$(echo "$TWS" | head -1)
for i in 1 2 3; do
  t=qrec3_v3_$i
  DISPLAY=:0 nice -n 15 ffmpeg -y -loglevel error -f x11grab -framerate 15 -video_size 1850x1000 -i :0.0+70,64 -c:v libx264 -preset ultrafast -crf 28 -pix_fmt yuv420p $V/$t.mp4 < /dev/null &
  FF=$!
  bash $D/run_f.sh $t 3 150 route_name:=outer_u2 v_max:=3.0 rpm_model_max_throttle:=0.38 $SPD $TILT $EXTRA > $D/out_$t.txt 2>&1
  kill -INT $FF; wait $FF 2>/dev/null
  aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log); stuck=$(grep -c 'スタック検出' $D/launch_$t.log)
  echo "$(date +%H:%M) $t aeb=$aeb stuck=$stuck $(python3 -c "import json;d=json.load(open('$D/res_$t.json'));print(d['completed'],d['total_time_s'],d['lap_times'],'救済',d['rescues'],'壁',d['wall_hits'],'接触',d.get('body_contacts'),'すき間',d['body_clear_min_m'])" 2>&1) → $V/$t.mp4" >> $D/qrec3.log
done
for w in $TWS; do DISPLAY=:0 python3 $WS restore $w; done
echo RECDONE >> $D/qrec3.log
