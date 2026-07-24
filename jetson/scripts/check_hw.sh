#!/bin/bash
# ハードウェア接続確認 (走行前チェック)
echo "=== シリアルポート ==="
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || echo "  見つかりません"

echo ""
echo "=== I2C バス1 (MPU-9250 は 0x68) ==="
if command -v i2cdetect >/dev/null; then
  sudo i2cdetect -y -r 1
else
  echo "  i2cdetect がありません: sudo apt install i2c-tools"
fi

echo ""
echo "=== CSI カメラ ==="
if command -v gst-launch-1.0 >/dev/null; then
  timeout 5 gst-launch-1.0 nvarguscamerasrc num-buffers=1 ! fakesink 2>&1 | tail -3
else
  echo "  gstreamer がありません"
fi

echo ""
echo "=== ROS ノード ==="
ros2 node list 2>/dev/null || echo "  ROS が起動していません"
