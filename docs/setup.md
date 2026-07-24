# セットアップ手順

---

## Jetson Orin Nano

### 前提

- JetPack 6.x (Ubuntu 22.04)
- ROS 2 **Humble**

### 1. ROS 2 と依存パッケージ

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-py-trees ros-humble-py-trees-ros \
  ros-humble-cv-bridge ros-humble-tf2-ros ros-humble-vision-opencv \
  ros-humble-rqt-image-view ros-humble-rqt-plot \
  python3-colcon-common-extensions python3-rosdep
```

```bash
sudo apt install -y python3-serial python3-smbus2 python3-yaml i2c-tools
```

```bash
# BehaviorTree の GUI ビューア (任意)
sudo apt install -y ros-humble-py-trees-ros-viewer
```

> OpenCV は JetPack 同梱のものを使う。`pip install opencv-python` は
> CUDA/GStreamer 対応が外れて `nvarguscamerasrc` が使えなくなるので**入れないこと**。

```bash
# GStreamer 対応が有効か確認 (GStreamer: YES であること)
python3 -c "import cv2; print(cv2.getBuildInformation())" | grep -i gstreamer
```

### 2. 権限

```bash
# シリアルポート
sudo usermod -aG dialout $USER
```

```bash
# I2C
sudo usermod -aG i2c $USER
```

一度ログアウト/ログインする。

```bash
# udev で Arduino を固定名にする (任意だが推奨)
sudo tee /etc/udev/rules.d/99-minicar.rules > /dev/null <<'EOF'
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", SYMLINK+="minicar_arduino", MODE="0666"
EOF
sudo udevadm control --reload-rules && sudo udevadm trigger
```

固定名にした場合は `hw_params.yaml` の `port` を `/dev/minicar_arduino` にする。

### 3. ビルド

```bash
cd ~/minicarbattle2026
./jetson/scripts/build.sh
```

```bash
source ~/minicarbattle2026/jetson/ros_ws/install/setup.bash
```

`.bashrc` に追記しておくと楽:

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/minicarbattle2026/jetson/ros_ws/install/setup.bash" >> ~/.bashrc
```

> メッセージ定義 (`minicar_msgs`) を変更したときは
> `./jetson/scripts/rebuild.sh` でクリーンビルドすること。
> 差分ビルドだと古いヘッダが残って原因不明のエラーになる。

### 4. 電力モード

レース中は最大性能で動かす。

```bash
sudo nvpmodel -m 0        # MAXN
sudo jetson_clocks
```

---

## Arduino Nano V3.0

### 1. ライブラリ

Arduino IDE のライブラリマネージャで以下を導入:

- **VL53L1X** (作者: Pololu)

`Servo` と `Wire` は標準で入っている。

### 2. 書き込み

| 設定 | 値 |
|---|---|
| ボード | Arduino Nano |
| プロセッサ | ATmega328P (**Old Bootloader** の場合あり) |
| ポート | `/dev/ttyUSB0` |

`arduino/minicar_fw_2026/minicar_fw_2026.ino` を開いて書き込む。

> 「avrdude: stk500_recv(): programmer is not responding」が出る場合は
> プロセッサを **ATmega328P (Old Bootloader)** に切り替える。
> FTDI 版の互換 Nano は旧ブートローダのものが多い。

### 3. 動作確認

書き込み後、シリアルモニタ (115200 baud) を開くとバイナリが流れる。
文字化けして見えるのが正常 (テキストプロトコルではないため)。

`DEBUG` を有効にしたい場合は `.ino` 冒頭の定数を調整するか、
Jetson 側で `ros2 topic echo /vehicle_status` を見るほうが早い。

---

## 動作確認 (実車なし)

PC でも Jetson でも、ROS さえあればシミュレータで一通り動く。

```bash
ros2 launch minicar_sim sim.launch.py mode:=qualify
```

別ターミナルで:

```bash
ros2 topic pub -1 /run std_msgs/Bool "data: true"
```

```bash
ros2 topic echo /behavior/state
```

区間を進むにつれて
`LANE_FOLLOW` → `TUNNEL_TOF` → `LIGHT_CAM` → `MU_CHANGE` → `ROUGH`
→ `ARROW_GATE` → `NARROW_CAM` → `SLOPE` → ... と遷移すれば正常。

```bash
# スタック脱出の検証 (20秒後に3秒間スタックさせる)
ros2 launch minicar_sim sim.launch.py inject_stuck_at_s:=20.0
```

```bash
# 決勝モード (3分後に駐車フェーズへ)
ros2 launch minicar_sim sim.launch.py mode:=final
```

---

## BehaviorTree のロジックだけをテスト

ROS 不要。PC で完結する。

```bash
pip install py_trees
python3 jetson/ros_ws/src/minicar_behavior/scripts/test_tree.py
```

```
=== 21/21 件成功 ===
```

---

## トラブルシューティング

| 症状 | 原因と対処 |
|---|---|
| `カメラを開けませんでした` | 他プロセスが CSI を掴んでいる。`sudo systemctl restart nvargus-daemon` |
| `シリアルポートを開けません` | `dialout` グループに入っていない / ポート名が違う |
| `I2C 読み出し失敗` | `sudo i2cdetect -y -r 1` で 0x68 が見えるか確認。配線とプルアップ |
| VL53L1X が片方だけ動く | XSHUT の配線ミス。起動順序でアドレスを振っているので D4/D5 を確認 |
| 車が全く動かない | `ros2 topic echo /vehicle_status` で `armed` と `failsafe` を確認。`failsafe: true` なら指令が届いていない |
| 車が起動直後に暴れる | `hw_params.yaml` の `throttle_neutral_us` がずれている |
| `/lane_info` が常に `valid: false` | BEV 未較正か床色閾値。`debug_view:=true` で確認 |
| ビルドで `minicar_msgs` が見つからない | `rebuild.sh` でクリーンビルド |
| 周回がカウントされない | `lap_length_m` と `course_direction` を確認 |
