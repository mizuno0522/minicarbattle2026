#!/bin/bash
# 分割 sim の PC 側 (シミュレータ) を構築する。docs/sim_split.md の 1〜3 章。
#
#   sudo ./jetson/scripts/install_sim_host.sh [有線NIC名(既定 enp5s0)]
#
# 何度実行してもよい (既に入っているものは飛ばす)。
# ビルドは root で行わないので、終わったら一般ユーザーで:
#   source /opt/ros/humble/setup.bash && ./jetson/scripts/build.sh

set -u
IFACE="${1:-enp5s0}"
PC_IP="192.168.0.20/24"

if [ "$(id -u)" -ne 0 ]; then
  echo "sudo で実行してください: sudo $0 $*" >&2
  exit 1
fi

echo "=== 0. Ubuntu の jammy-updates ==="
# jammy-updates が無いと、導入済みライブラリ (jammy-updates 版) と
# ROS が引く -dev パッケージ (jammy 無印版) の版が合わず
# 「壊れた変更禁止パッケージがあります」で止まる (qtbase5-dev 等)。
if grep -rhE '^deb .* jammy-updates' /etc/apt/sources.list /etc/apt/sources.list.d/ >/dev/null 2>&1; then
  echo "  jammy-updates は有効"
else
  echo "deb http://jp.archive.ubuntu.com/ubuntu/ jammy-updates main restricted universe multiverse" \
    > /etc/apt/sources.list.d/jammy-updates.list
  echo "  jammy-updates を追加 (/etc/apt/sources.list.d/jammy-updates.list)"
fi

echo ""
echo "=== 1. ROS 2 Humble の apt リポジトリ ==="
apt-get install -y software-properties-common curl
add-apt-repository -y universe
if [ ! -f /usr/share/keyrings/ros-archive-keyring.gpg ]; then
  curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg || exit 1
fi
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
  > /etc/apt/sources.list.d/ros2.list
# 他の (古いローカル CUDA 等の) リポジトリでエラーが出ても ROS 側が取れれば続ける
apt-get update || echo "★apt-get update で一部エラー (ROS 以外なら無視してよい)"

echo ""
echo "=== 2. ROS 2 と依存パッケージ ==="
apt-get install -y ros-humble-desktop \
  ros-humble-py-trees ros-humble-py-trees-ros ros-humble-cv-bridge \
  ros-humble-tf2-ros ros-humble-vision-opencv \
  python3-colcon-common-extensions python3-rosdep \
  python3-scipy python3-yaml python3-numpy python3-opencv chrony || exit 1

echo ""
echo "=== 3. 有線 IP ($IFACE → $PC_IP) ==="
if nmcli -t -f NAME con show | grep -qx sim_link; then
  echo "  sim_link 接続は作成済み"
else
  nmcli con add type ethernet ifname "$IFACE" con-name sim_link \
       ip4 "$PC_IP" ipv4.never-default yes ipv6.method disabled
fi
# ケーブル未接続だと up は失敗するが、繋いだ時点で自動で上がる
nmcli con up sim_link 2>/dev/null || echo "  (ケーブル未接続のため up は保留。接続すると自動で有効になる)"

echo ""
echo "=== 4. 時刻同期 (PC = chrony サーバ) ==="
mkdir -p /etc/chrony/conf.d
cat > /etc/chrony/conf.d/sim_link.conf <<'EOF'
# 分割 sim: Jetson (192.168.0.15) へ時刻を配る。上流 NTP が無くても配る
allow 192.168.0.0/24
local stratum 8
EOF
systemctl enable --now chrony
systemctl restart chrony

echo ""
echo "=== 5. ファイアウォール ==="
if command -v ufw >/dev/null && ufw status | grep -q "Status: active"; then
  ufw allow from 192.168.0.0/24
else
  echo "  ufw 無効 (何もしない)"
fi

echo ""
echo "=== 完了。一般ユーザーで続けてビルド: ==="
echo "  source /opt/ros/humble/setup.bash"
echo "  cd ~/minicarbattle2026 && ./jetson/scripts/build.sh"
