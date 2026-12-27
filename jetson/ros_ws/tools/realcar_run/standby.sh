#!/bin/bash
# 待機起動 (発進はしない)。usage: standby.sh <start_lane 1|2|3> [race.launch.py の追加引数]
# 既定は 2026-10-12 の予選 3 周 55.81 秒の構成 (経路 outer_u・直線 3.0 m/s)。変えるときは ROUTE= / VMAX= を前に付ける
# ✎ 2026-10-14 (実機は未走行):
#   scan_latency_s 0.11 → 0.015。実機の LiDAR の遅れは 0.01〜0.02 s だった (録画 6 本)。この値は照合の姿勢の戻しにも使うので、
#   0.11 のままだと位置が 0.3 m 先行する。
#   EST=esc で速度の見積もりを実測の式に (既定 lag = 10/12 と同じ)。esc は見積もりが約 15% 下がるぶん実速度が上がる
#   (sim: 同じ 3.0 / 5.5 / 2.0 で 3 周 55.2〜56.9 → 53.4〜54.9 秒、横加速度 99% 点 4.0 → 4.8〜5.2)。最初の 1 本は
#   EST=esc で起動して tune.py ay=4.5 (10/12 に通した 1 つ下の段) から。目標を 2.6 / 4.1 / 1.5 に落とす案は sim で 62 秒と遅すぎた
S="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash; source /home/jetson/ros_ws/install/setup.bash; source /home/jetson/ros_ws/scratchpad/realcar_run/car_env.sh
export PYTHONNOUSERSITE=1 MINICAR_SCAN_TOPIC=/scan_raw
# ✎ 2026-10-29: ②坂道の切れ目は地図 (5.95〜7.05) より東。L2 西行きの LiDAR で仕切りの点が 6.55 まで続き 7.55 から再開
#   (10/15 の光線の見積もりは 6.35〜7.35)。地図・sim の壁・SLOPE 領域をそろえて動かす。★巻き尺で未確認。近道の経路は旧い切れ目を通るので使わない
#   ★16:47 の実機で L1 東行きが崩れたので既定は地図のまま (SLOPE_GAP=6.55,7.55 を付けたときだけ動かす)
export MINICAR_SLOPE_GAP=${SLOPE_GAP:-}
LANE=${1:-1}; shift
. $S/ports.sh; check_ports || exit 1     # ✎ 2026-12-27: LiDAR が A1M8 (USB) に
# ✎ 2026-10-29: VMAX/ROUTE の付け忘れで既定 3.0・outer_u のまま低速確認のつもりで出し、壁に当たった。既定に頼らせない
if [ -z "$VMAX" ] || [ -z "$ROUTE" ]; then
  echo "VMAX= と ROUTE= を必ず付ける (例: VMAX=0.4 ROUTE=outer bash arm.sh 1)。起動しない" >&2; exit 1
fi
# ✎ 2026-10-29: 曲がれない経路では起動しない (outer で北東・L2 西端の壁に当たり続け、車が壊れかけた)。
#   上限は vehicle_m05real.yaml (route_guide) と同じ 1.65 1/m・弧長 1 m
python3 /home/jetson/ros_ws/install/minicar_planning/lib/minicar_planning/route_guide.py --check "$ROUTE" 1.65 1.0 || {
  echo "ROUTE=$ROUTE は車の舵で曲がれない。起動しない" >&2; exit 1; }
# ✎ 2026-11-05: 床フィルタを動的版に (旧版は scan_floor_filter_static_1010.py)。★既定は素通し (FLOOR=true で有効)。
#   傾き入り sim の閉ループで完走 8/12 (なし) → 2/12 (動的) と悪化した。壁の下をくぐった奥の床が遠くの壁の代わりの
#   手がかりになっていて、それを消すと北東の角で減速が遅れるのが疑い。実機 (今の台) で未走行。11/7 に A/B してから決める。
#   走行中の切り替え: ros2 param set /scan_floor_filter enable true|false
# ✎ 2026-11-07 夜: TILT=<前下がりの度> で静的な傾きフィルタ (scan_tilt_filter.py) に替える。ビームが壁の下端 30 mm より低くなる距離より先の
#   点を向きごとに捨てる (なぜ 5 回の真因 D: 照合が「壁ではありえない点」を物理で判定していなかった)。11/7 の実測で前下がり 0.7 度
if [ -n "$TILT" ]; then
  nohup python3 $S/scan_tilt_filter.py --ros-args -p enable:=true -p pitch_deg:=$TILT -p roll_deg:=${TILT_ROLL:-0.0} -p height_m:=0.08 > $S/filter.log 2>&1 &
  echo "傾きフィルタ: 前下がり $TILT 度・横 ${TILT_ROLL:-0.0} 度"
else
nohup python3 $S/scan_floor_filter.py --ros-args -p enable:=${FLOOR:-false} > $S/filter.log 2>&1 &
fi
# ✎ 2026-11-07: 「スロットル → 速さ」の式を 1 か所に。CAR_GAIN を付けると、速度制御の見込み (ff = 1/g, offset) と
#   ブリッジの見積もり (esc の傾き g) を同じ式から出す。前は見込み 10×(thr−0.075)・見積もり 9.0×(thr−0.045)・sim の車 12×(thr−0.045)
#   が別々に較正されていて、sim で目標の 1.5 倍で走っていた (minicar-sim-qualify-rootcause-1107)。切片も見積もりへ渡す
#   ★実機 10/29 の定常 (thr 0.10〜0.19、5600 点) は 12×(thr−0.060)。q.sh は CAR_GAIN=12.0 CAR_OFF=0.060
CARARGS=""
if [ -n "$CAR_GAIN" ]; then
  CAR_OFF=${CAR_OFF:-0.045}
  CARARGS="ff_gain:=$(python3 -c "print(round(1.0/$CAR_GAIN,4))") ff_offset:=$CAR_OFF rpm_model_esc_gain:=$CAR_GAIN rpm_model_fwd_offset:=$CAR_OFF"
  EST=esc
  echo "スロットル → 速さ: ${CAR_GAIN}×(thr−${CAR_OFF}) から見込みと見積もりを出す ($CARARGS)"
fi
nohup ros2 launch minicar_bringup race.launch.py mode:=qualify serial_port:=$(nano_port) start_lane:=$LANE route_name:=${ROUTE:-outer_u} v_max:=${VMAX:-3.0} vehicle:=m05real map_wall_tol_m:=0.30 scan_latency_s:=${SCAN_LAT:-0.015} rpm_model_kind:=${EST:-lag} $CARARGS "$@" > $S/race_run.log 2>&1 &
echo "起動した (lane $LANE)。ログ: $S/race_run.log"
