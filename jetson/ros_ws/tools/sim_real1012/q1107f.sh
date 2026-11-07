#!/bin/bash
# ★ F 版: 速度制御の見込みのスロットルを sim の車 (=11/4 に実機の録画へ合わせた式) 12×(thr−0.045) の逆に (ff 0.0833・0.045)
# 11/7 夜: 11/8 の段取り (q.sh の段 1/2/3、外周 outer_u・P1) を sim で各 3 本。実機と同じ構成:
#   車の速度 12×(thr−0.045)・ブリッジの見積もり 9.0/0.045・スロットル上限は v から (0.189/0.334/0.38)、
#   LiDAR は /scan_raw → 床フィルタ素通し (standby の既定)、台は 11/7 に合わせ直した値 (前下がり 0.7・横 0・高さ 8 cm)
D=/home/jetson/ros_ws/scratchpad/sim_real1012
export ROS_DOMAIN_ID=61 FARGS="-p enable:=false"
SPD="real_fwd_gain:=12.0 real_fwd_offset:=0.045 rpm_model_fwd_gain:=9.0 rpm_model_fwd_offset:=0.045"
TILT="lidar_height_m:=0.08 lidar_pitch_deg:=${PITCH:-0.7} lidar_roll_deg:=0.0 lidar_pitch_per_decel_deg:=0.2 lidar_vib_deg:=0.25"
for i in $(seq ${START:-1} ${N:-3}); do
  for c in 1 2 3; do
    case $c in 1) V=1.0; MT=0.189; TO=200;; 2) V=2.0; MT=0.334; TO=150;; 3) V=3.0; MT=0.38; TO=150;; esac
    t=q7f_v${c}_$i
    bash $D/run_d.sh $t 3 $TO route_name:=outer_u v_max:=$V rpm_model_max_throttle:=$MT $SPD $TILT ff_gain:=0.0833 ff_offset:=0.045 > $D/out_$t.txt 2>&1
    echo "$(date +%H:%M) $t aeb=$(grep -c '強制ブレーキ' $D/launch_$t.log) coll=$(grep -c '衝突検出' $D/launch_$t.log) doubt=$(grep -c '疑わし' $D/launch_$t.log) $(python3 -c "import json;d=json.load(open('$D/res_$t.json'));print('完走',d['completed'],d['total_time_s'],d['lap_times'],'救済',d['rescues'],'壁',d['wall_hits'],'接触',d.get('body_contacts'),'すき間',d['body_clear_min_m'],'p95ms',d['mppi_solve_p95_ms'],d.get('body_contact_xy',[])[:3])" 2>&1)" >> $D/q1107f.log
  done
done
echo ALLDONE >> $D/q1107f.log
