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

## 動作確認 (実車なし / RViz2)

PC でも Jetson でも、ROS さえあればシミュレータと RViz2 で一通り動く。
RViz2 は `ros-humble-desktop` に含まれる（[セットアップ手順1](#1-ros-2-と依存パッケージ)で導入済み）。

```bash
# シミュレータ + RViz2 が同時に立ち上がる
ros2 launch minicar_sim sim.launch.py mode:=qualify
```

別ターミナルでスタート:

```bash
ros2 topic pub -1 /run std_msgs/Bool "data: true"
```

### RViz2 に表示されるもの

| 表示 | 色 | 意味 |
|---|---|---|
| コースの壁 | 茶 | SPF材ウォールの内周・外周 |
| ギミック区間ラベル | 区間色 | TUNNEL / ARROW_GATE など7区間 |
| 自車 | 青＋橙＋赤 | **橙のバンパー=前 / 暗赤=後**。黄色の矢印が進行方向 |
| 前輪タイヤ | 黒 | **舵角ぶん傾く**のでステアリングが見える |
| 他車 | 赤 | `spawn_opponent:=true` のとき |
| ToF/超音波の光線 | 緑/橙 | 左右ToF・前方超音波の計測値。無効値は薄く表示 |
| コリドー中心線 | 紫 | `/lane_info` の目標中心線 |
| **走行軌跡** | 青→赤 | **通過時の速度**（青=遅い / 緑=中 / 赤=速い） |
| 状態ラベル | 速度色 | `/behavior/state` ・周回数 ・現在速度 [m/s] |

前後の向き・ステアリングのキレ角・区間ごとの通過速度が、走らせながらひと目で分かる。
視点は自車追従（真上から）。RViz2 の Views パネルで `WholeCourse` に切り替えると
コース全体を俯瞰でき、軌跡の色でどこが速く・どこが遅いかが見える。

### 状態遷移の確認

```bash
ros2 topic echo /behavior/state
```

区間を進むにつれて
`LANE_FOLLOW` → `TUNNEL_TOF` → `LIGHT_CAM` → `MU_CHANGE` → `ROUGH`
→ `ARROW_GATE` → `NARROW_CAM` → `SLOPE` → ... と遷移すれば正常。

### シナリオ別

```bash
# 決勝の他車追い越し (前を走る仮想他車=赤 を1台配置)
ros2 launch minicar_sim sim.launch.py mode:=final spawn_opponent:=true
```

RViz2 で赤い他車に近づくと、行動が `OVERTAKE` に切り替わり、
自車が横にオフセットして抜いていく様子が見える。

```bash
# スタック脱出の検証 (20秒後に3秒間スタックさせる)
ros2 launch minicar_sim sim.launch.py inject_stuck_at_s:=20.0
```

```bash
# 決勝モード (3分後に駐車フェーズへ)
ros2 launch minicar_sim sim.launch.py mode:=final
```

```bash
# RViz2 を使わない (SSH 経由・ヘッドレス環境など)
ros2 launch minicar_sim sim.launch.py rviz:=false
```

> **RViz2 で何も表示されないとき**: 左の Displays パネルで Fixed Frame が
> `odom` になっているか確認する。また `ros2 topic hz /sim/markers` で
> マーカーが流れているか、`ros2 topic echo /tf` で odom→base_link の
> TF が出ているかを確認する。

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
