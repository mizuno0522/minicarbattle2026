#!/bin/bash
# ハードウェア接続確認 (走行前チェック)
#
# 目的は「つないだつもりで実は無かった」を launch する前に潰すこと。
# 依存パッケージの欠落もここで見る。python3-serial が無いだけで
# arduino_bridge が即死し、車は一切動かない。

ng=0

echo "=== Python 依存 ==="
for m in serial smbus2 py_trees cv2 numpy scipy; do
  if python3 -c "import $m" 2>/dev/null; then
    echo "  OK    $m"
  else
    echo "  ★欠落 $m"
    ng=1
  fi
done
echo "  (欠落時: sudo apt install -y python3-serial python3-smbus2 ros-humble-py-trees)"

echo ""
echo "=== シリアルポート (Arduino) ==="
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || { echo "  ★見つかりません"; ng=1; }

echo ""
echo "=== I2C バス1 (MPU-9250 は 0x68) ==="
if command -v i2cdetect >/dev/null; then
  sudo i2cdetect -y -r 1
else
  echo "  ★i2cdetect がありません: sudo apt install i2c-tools"
  ng=1
fi

echo ""
echo "=== CSI カメラ ==="
if command -v gst-launch-1.0 >/dev/null; then
  timeout 5 gst-launch-1.0 nvarguscamerasrc num-buffers=1 ! fakesink 2>&1 | tail -3
else
  echo "  ★gstreamer がありません"
  ng=1
fi

echo ""
echo "=== LiDAR (北陽 UST-20LX / 無制限部門) ==="
LIDAR_IP="${LIDAR_IP:-192.168.0.10}"
if ros2 pkg prefix urg_node >/dev/null 2>&1; then
  echo "  OK    ドライバ urg_node"
else
  echo "  ★欠落 urg_node: sudo apt install -y ros-humble-urg-node"
  ng=1
fi
if ping -c 1 -W 2 "$LIDAR_IP" >/dev/null 2>&1; then
  echo "  OK    $LIDAR_IP に到達"
else
  echo "  ★到達できません: $LIDAR_IP"
  echo "        NIC の IP を確認 (同じサブネットの固定 IP が要る):"
  ip -br addr | sed 's/^/          /'
  ng=1
fi

echo ""
echo "=== 電力モード (レースは MAXN) ==="
# nvpmodel -q は sudo 無しで引ける。sudo を付けるとパスワード待ちで失敗し、
# しかも sed へのパイプで終了ステータスが潰れて || が発火せず、
# **何も出ないまま素通り**していた (走行前チェックとして機能していなかった)。
if ! command -v nvpmodel >/dev/null; then
  echo "  ★nvpmodel がありません"; ng=1
else
  pm=$(nvpmodel -q 2>/dev/null)
  if [ -z "$pm" ]; then
    echo "  ★取得できません"; ng=1
  else
    echo "$pm" | sed 's/^/  /'
    echo "$pm" | grep -qi MAXN || { echo "  ★MAXN ではありません"; ng=1; }
  fi
fi

echo ""
echo "=== ROS ノード ==="
ros2 node list 2>/dev/null || echo "  ROS が起動していません"

echo ""
if [ "$ng" -eq 0 ]; then
  echo "=== 判定: 問題なし ==="
else
  echo "=== 判定: ★の項目を直すこと ==="
  echo "  LiDAR を積まない構成で走らせるなら:"
  echo "    ros2 launch minicar_bringup race.launch.py use_lidar:=false"
fi
exit $ng
