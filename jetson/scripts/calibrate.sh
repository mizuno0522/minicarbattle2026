#!/bin/bash
# 較正のメニュー。順番と用意するものを表示し、選んだ較正スクリプト (jetson/ros_ws/tools/calib/) を実行する。
#
#   ./jetson/scripts/calibrate.sh          # メニュー
#   ./jetson/scripts/calibrate.sh 3        # 番号を直接
#
# 前提: 別の端末で  ros2 launch minicar_bringup calibration.launch.py  (センサだけ。制御は起動しない)
# 各スクリプトは結果を表示し、--write を付けたときだけ yaml を書き換える (元は <名前>.<日時>.bak に残る)。
# 記録は ~/calib_logs/<日付>/ に残る。手順の説明は docs/calibration.md。
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/../ros_ws" && pwd)"
CAL="$WS/tools/calib"
export PYTHONNOUSERSITE=1      # build.sh と同じ (~/.local の numpy 等で ROS が壊れるのを避ける)
set +u      # ROS の setup.bash は未定義の変数を参照する
# shellcheck disable=SC1091
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
set -u

# 番号|名前|用意するもの|コマンド (書き込みの有無は実行前に聞く)
ITEMS=(
"1|IMU 加速度の 6 面較正 (accel_calib)|mpu9250_node を止める (I2C を直接読む)。車体か基板を 6 方向に置き替える|python3 $WS/src/minicar_localization/scripts/accel_calib.py"
"2|IMU の静止確認 (ジャイロのバイアス・ドリフト・傾き)|水平な床に置いて触らない 30 秒|python3 $CAL/imu_calib.py"
"3|地磁気の較正 fit ★最優先|鉄の少ない床。走るときの構成 (電池・ESC を載せる)。水平に 2 周 (+できれば 8 の字)|python3 $CAL/mag_calib.py fit"
"4|地磁気の確かめ check|mpu9250_node を再起動した後。水平に 1〜2 周|python3 $CAL/mag_calib.py check"
"5|地磁気のモーター乱れ motor|車輪を浮かせる台。車体は動かさない|python3 $CAL/mag_calib.py motor"
"6|ステアの PWM (中央・左右端)|前輪を浮かせる。定規 (前輪がまっすぐか)|python3 $CAL/steer_calib.py pwm"
"7|スロットル・ESC (デッドバンド・向き)|駆動輪を浮かせる。ESC の電源|python3 $CAL/throttle_calib.py"
"8|車輪速の縮尺 (メジャー 5 m)|床に 5.00 m の直線。手で押す (--drive で走らせる)|python3 $CAL/wheel_scale_calib.py tape"
"9|車輪速の縮尺 (LiDAR で前の壁)|平らな壁に正対して 3〜5 m の直線|python3 $CAL/wheel_scale_calib.py lidar"
"10|LiDAR の取付 (yaw・横・前後)|まっすぐな板の横に平行に (角なら前も)。メジャー|python3 $CAL/lidar_mount_calib.py"
"11|ToF・超音波 (ずれ・不安定さ)|白い板 30 cm 角、メジャー (0.2 / 0.5 / 1.0 m)|python3 $CAL/range_calib.py measure --open"
"12|ToF・超音波のライブ表示|配線を揺すって途切れを探す|python3 $CAL/range_calib.py live"
"13|舵の実現率 (一定舵で円)|床に直径 1.5 m 以上の空き。8. の後で|python3 $CAL/steer_calib.py radius"
"14|コースの向きと地磁気 heading|コースで。スタートの直線の壁に平行に 0/90/180/270 度に置く|python3 $CAL/mag_calib.py heading"
)

show_menu() {
    cat <<'EOF'

==================================================================
 較正メニュー (上から順に。★は今週末の初走行までに必ず)
==================================================================
 前提: 別の端末で ros2 launch minicar_bringup calibration.launch.py
       (1. だけは mpu9250_node を止めて実行)。接続確認は手順書 0.
EOF
    for it in "${ITEMS[@]}"; do
        IFS='|' read -r n name prep cmd <<<"$it"
        printf " %3s. %s\n      用意: %s\n" "$n" "$name" "$prep"
    done
    cat <<'EOF'
------------------------------------------------------------------
 ★ 3 → 4 → 5 (地磁気。fusion が向きに使う)、2、6、7、8 か 9、10
   14 はコースで (偏角)。書き換えたノードは再起動 (symlink-install なので build 不要)
------------------------------------------------------------------
EOF
}

run_item() {
    local sel="$1" found=0
    for it in "${ITEMS[@]}"; do
        IFS='|' read -r n name prep cmd <<<"$it"
        [ "$n" = "$sel" ] || continue
        found=1
        echo ""
        echo "=== $n. $name ==="
        echo "用意: $prep"
        echo "コマンド: $cmd"
        echo "(オプションは --help で。例: lidar_mount は --side left --side-dist 0.20)"
        read -r -p "追加の引数 (空で無し): " extra
        read -r -p "結果を yaml に書き込む (--write)? [y/N]: " w
        local wflag=""
        if [ "$n" != "1" ] && [ "$n" != "12" ] && { [ "$w" = "y" ] || [ "$w" = "Y" ]; }; then
            wflag="--write"
        fi
        if [ "$n" = "1" ] && { [ "$w" = "y" ] || [ "$w" = "Y" ]; }; then
            echo "(accel_calib.py は自分で accel_calib.yaml を書く)"
        fi
        echo ""
        # shellcheck disable=SC2086
        (cd "$WS" && $cmd $extra $wflag)
        echo ""
        echo "=== $n. 終了 (終了コード $?) ==="
    done
    [ "$found" = 1 ] || echo "番号 $sel はありません"
}

if [ $# -ge 1 ]; then
    run_item "$1"
    exit 0
fi
while true; do
    show_menu
    read -r -p "番号 (q で終了): " sel || break
    [ "$sel" = "q" ] && break
    [ -z "$sel" ] && continue
    run_item "$sel"
    read -r -p "Enter でメニューへ " _ || break
done
