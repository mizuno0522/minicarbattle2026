#!/bin/bash
# 分割 sim (PC = シミュレータ / Jetson = 車両スタック) の ROS 通信設定。
#
#   source ~/minicarbattle2026/jetson/scripts/sim_link_env.sh
#
# PC と Jetson の両方で、ros2 を起動する全ターミナルで source する。
# ★ Jetson 1 台で sim.launch.py を回すときは source しないこと
#    (有線が繋がっていないと DDS の発見が有線側に縛られて通信できない)。
#
# やること:
#   1. ROS_DOMAIN_ID を両マシンで揃え、localhost 限定を外す
#   2. Fast DDS の UDP を有線 NIC の IP だけに縛る
#      (PC の Wi-Fi / docker0、Jetson の Wi-Fi に発見パケットが流れると、
#       届かない経路へ送り続けて遅延・取りこぼしの原因になる)
#   3. 同一マシン内は共有メモリ (SHM) のまま
#
# 有線 IP は 192.168.0.0/24 から自動で拾う (SIM_LINK_IP で上書き可)。
#   Jetson: 192.168.0.15 (docs/setup.md の LiDAR 用設定をそのまま使う)
#   PC    : 192.168.0.20

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
  echo "source で読み込んでください: source $0" >&2
  exit 1
fi

SIM_LINK_SUBNET="${SIM_LINK_SUBNET:-192.168.0.}"
if [ -z "$SIM_LINK_IP" ]; then
  SIM_LINK_IP=$(ip -4 -o addr show | awk '{print $4}' | cut -d/ -f1 \
                | grep "^${SIM_LINK_SUBNET//./\\.}" | head -1)
fi
if [ -z "$SIM_LINK_IP" ]; then
  echo "★有線 IP (${SIM_LINK_SUBNET}x) が見つかりません。ケーブルと nmcli 設定を確認:" >&2
  ip -br addr >&2
  return 1
fi

# ~/.local の pip パッケージ (empy 4.x / numpy 2.x 等) が apt の ROS 依存を
# 上書きするとビルドも実行も壊れる (rosidl の BUFFERED_OPT エラー、cv2 の
# numpy.core.multiarray エラー)。ROS には apt 版だけを見せる。
export PYTHONNOUSERSITE=1

# Jetson の既定 52 は車の中専用 (ループバックだけ、2026-10-15)。分割 sim は 42 (上書き可: 81/82 など)
[ "${ROS_DOMAIN_ID:-}" = 52 ] && unset ROS_DOMAIN_ID
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

_xml="$HOME/.ros/fastdds_sim_link.xml"
mkdir -p "$HOME/.ros"
cat > "$_xml" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>wired_udp</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList>
        <address>${SIM_LINK_IP}</address>
      </interfaceWhiteList>
    </transport_descriptor>
    <transport_descriptor>
      <transport_id>local_shm</transport_id>
      <type>SHM</type>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="sim_link" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>wired_udp</transport_id>
        <transport_id>local_shm</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
EOF
export FASTRTPS_DEFAULT_PROFILES_FILE="$_xml"
unset _xml

# 設定を変えたら ros2 daemon は古い設定のまま残るので作り直す
ros2 daemon stop >/dev/null 2>&1

echo "sim_link: IP=${SIM_LINK_IP} ROS_DOMAIN_ID=${ROS_DOMAIN_ID} RMW=${RMW_IMPLEMENTATION}"
