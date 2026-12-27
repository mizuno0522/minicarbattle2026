# race2.sh・race3.sh・race_ghost.sh が読む: 模擬する LiDAR の構成。LIDAR=ust (既定) | a1m8
#   ust  … 北陽 UST-20LX 相当 (20 Hz・270 度・0.25 度刻み・ゆがみなし) と超音波・ToF あり。2026-12-27 に返却した前の構成
#   a1m8 … 今の車 (RPLIDAR A1M8 とカメラ、超音波・ToF なし)。設定は tools/sim_real1012/run_a1.sh の A1=1 と同じ:
#          7.2 Hz・359.7 度・1/3 度刻み・1 周のあいだの車の動きでゆがむ・距離の 0.5 % のノイズ。sim は /scan_a1 に出し、
#          車ごとに scan_deskew.py (実機と同じノード) がゆがみを直して /scan に出す。range_sensors:=none。
#          車側には health_age_grace_s:=0.17 (LIDAR_STACK_ARGS。sim.launch.py は車側も起動するので両方を渡す)
LIDAR="${LIDAR:-ust}"
case "$LIDAR" in
  ust)  LIDAR_SIM_ARGS=""; LIDAR_STACK_ARGS="" ;;
  a1m8) LIDAR_SIM_ARGS="scan_topic:=/scan_a1 lidar_rolling:=true lidar_rate_hz:=7.2 lidar_res_deg:=0.333333 lidar_fov_deg:=359.666667 lidar_noise_ratio:=0.005 range_sensors:=none"
        # 車側 (vehicle_stack): スキャンが約 7 Hz なので、融合の健全性の判定で LiDAR の古さを 0.17 s まで許す (実車の race.launch.py の a1m8 と同じ)
        LIDAR_STACK_ARGS="health_age_grace_s:=0.17" ;;
  *)    echo "LIDAR は ust か a1m8: '$LIDAR'" >&2; exit 1 ;;
esac
# start_deskew <ドメイン> <ログ>: a1m8 のとき、その車のドメインで scan_deskew.py を起動して PIDS に足す
start_deskew() {
  [ "$LIDAR" = a1m8 ] || return 0
  ROS_DOMAIN_ID=$1 ros2 run minicar_fusion scan_deskew.py --ros-args -p enable:=true > "$2" 2>&1 &
  PIDS+=($!)
}
echo "LiDAR の模擬: $LIDAR${LIDAR_SIM_ARGS:+ (sim: $LIDAR_SIM_ARGS / 車側: $LIDAR_STACK_ARGS)}"
