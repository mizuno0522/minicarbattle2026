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
# 無制限部門: 北陽 LiDAR (UST-20LX) のドライバ
sudo apt install -y ros-humble-urg-node
```

> **`python3-serial` / `python3-smbus2` / `ros-humble-urg-node` は
> 入れ忘れると起動時に初めて気付く**。前 2 つが無いと `arduino_bridge` と
> `mpu9250_node` が `ModuleNotFoundError` で即死し、車は一切動かない。
> 導入済みかは次で確認できる:
>
> ```bash
> python3 -c "import serial, smbus2; print('OK')"
> ros2 pkg prefix urg_node
> ```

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

```bash
# 現在のモードを確認 (MAXN_SUPER が出れば OK)
sudo nvpmodel -q
```

### 5. LiDAR (北陽 UST-20LX) — 無制限部門のみ

UST-20LX は **Ethernet 接続**。工場出荷の既定は `192.168.0.10:10940`。
Jetson の有線 NIC を同じサブネットの固定 IP にする。

```bash
# インタフェース名を確認 (Orin Nano の内蔵有線は enP8p1s0 等)
ip -br addr
```

```bash
# 固定 IP を割り当てる (インタフェース名は上で確認したものに置き換える)
sudo nmcli con add type ethernet ifname enP8p1s0 con-name lidar \
     ip4 192.168.0.15/24
sudo nmcli con up lidar
```

> 実機 (2026-09-30) では有線 NIC `enP8p1s0` が PC との有線 (192.168.10.3) と
> 兼用なので、既存の接続 `jetracer-link` に 192.168.0.15/24 を**追加**して
> 恒久化した (別の接続を作ると切り替わって片方が落ちる)。

```bash
# 疎通確認
ping -c 3 192.168.0.10
```

```bash
# ドライバ単体で動かして /scan が出るか見る
ros2 launch minicar_hw lidar.launch.py
# 別ターミナルで
ros2 topic hz /scan          # 40Hz 前後 (H01 は 1 スキャン 2161 点)
ros2 topic echo /scan --once | head -20
```

センサ側の IP を変えている場合は `minicar_hw/config/lidar.yaml` の
`ip_address` を直すか、起動時に `lidar_ip:=<アドレス>` を渡す。

> **★ 取付位置を実測すること。** `minicar_fusion/config/fusion.yaml` の
> `lidar_mount_x_m` / `lidar_mount_y_m` は base_link (車体中心) から見た
> LiDAR の位置。ここがずれると占有格子と地図照合が丸ごと前後にずれる。
> **sim 側 (`minicar_sim/config/sim.yaml`) と必ず同じ値にすること。**

---

## Arduino Nano V3.0

### 1. ライブラリ

Arduino IDE のライブラリマネージャで以下を導入:

- **VL53L0X** (作者: Pololu)

IDE では `Servo` と `Wire` は標準で入っている。

### 1b. GUI なしでビルド確認する (arduino-cli)

書き込みは IDE でよいが、**コンパイルが通るかだけを Jetson 上で確かめたい**
ときは arduino-cli が早い。sudo は要らない。

```bash
# 導入 (~/bin に置くだけ)
mkdir -p ~/bin && cd /tmp
curl -fsSLO https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_ARM64.tar.gz
tar xzf arduino-cli_latest_Linux_ARM64.tar.gz arduino-cli && mv arduino-cli ~/bin/
export PATH=$HOME/bin:$PATH
```

```bash
arduino-cli config init
arduino-cli core update-index
arduino-cli core install arduino:avr
arduino-cli lib install VL53L0X Servo    # ★ cli では Servo も明示的に要る
```

```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old \
  ~/minicarbattle2026/arduino/minicar_fw_2026
```

v3.1 の実測 (2026-08-16 時点): **Flash 12,126 / 30,720 B (39%)、
グローバル変数 717 / 2,048 B (35%)**。
(v3.0 = ToF 6 本のときは 11,854 B / 787 B)

> 書き込みまで cli でやる場合: `arduino-cli upload -p /dev/ttyUSB0
> --fqbn arduino:avr:nano:cpu=atmega328old <スケッチのディレクトリ>`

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

> **PC で動かす場合**: ROS の導入は `jetson/scripts/install_sim_host.sh`、落とし穴
> (jammy-updates 不足 / `~/.local` の pip パッケージ / AMD GPU の RViz2) は
> [sim_split.md](sim_split.md) の 1 章。手で `ros2` を叩く端末では先に
> `export PYTHONNOUSERSITE=1`。

```bash
# シミュレータ + RViz2 が同時に立ち上がる
ros2 launch minicar_sim sim.launch.py mode:=qualify
```

別ターミナルでスタート:

```bash
ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true"
```

(sim では数回送る。`-1` だと race_manager / BT の購読前に当たって車が動かないことがある)

### RViz2 に表示されるもの

| 表示 | 色 | 意味 |
|---|---|---|
| 床 | グレー | パンチカーペット (コース範囲) |
| ギミック路面 | 黒 / 緑 / 白 / 青 | ①暗幕トンネル / ④人工芝 (高μ) / ④滑り板 (低μ) / ⑦でこぼこマット。②坂道・③ライトは半透明 |
| コースの壁 | 赤 / 白 | SPF 材の板ごとの色 (course.WALL_COLORS) |
| ギミック区間ラベル | 区間色 | TUNNEL / ARROW_GATE など |
| 自車 | 青＋橙＋赤 | **橙のバンパー=前 / 暗赤=後**。黄色の矢印が進行方向 |
| 前輪タイヤ | 黒 | **舵角ぶん傾く**のでステアリングが見える |
| 他車 | 赤 | `spawn_opponent:=true` のとき |
| ToF/超音波の光線 | 緑/青/橙/赤 | 左右・斜め前 ToF、前後超音波の計測値。無効値は薄く表示 |
| **占有格子** | 赤紫 / 薄い水色 | `/fusion/local_map` の占有 / 空き。`sim_viz` がマーカーで描く (下の注) |
| コリドー中心線 | 紫 | `/lane_info` の目標中心線 |
| **走行軌跡** | 青→赤 | **通過時の速度**（青=遅い / 緑=中 / 赤=速い）。コース左外に凡例バー (0〜2.5 m/s) |
| 状態ラベル | 速度色 | `/behavior/state` ・周回数 ・現在速度 [m/s] |

前後の向き・ステアリングのキレ角・区間ごとの通過速度が、走らせながらひと目で分かる。
既定の視点はコース全景 (真上から)。Views パネルの `FollowCar` で自車追従に切り替えられる。

> **占有格子の注**: RViz2 の Map 表示 (`FusionGrid`) は AMD/Mesa の GPU ではシェーダの
> リンクに失敗して何も描かれない (起動ログの `indexed_8bit_image ... GLSL link result`)。
> そのため `sim_viz` が同じ格子を `/sim/markers` (ns `fusion_grid`) にも描く。
> Jetson (NVIDIA) では両方が重なって表示される。床とギミック路面は格子を隠さないよう z<0 に置いている。

#### レイアウト

| `rviz_config` | 画面 |
|---|---|
| `sim.rviz` (既定) | 開発用。Displays / Views パネル、カメラ、BEV |
| `sim_view.rviz` | 表示用。**左 = 車載カメラだけ / 右 = 速度バーまで入れたコース全景** (`use_camera:=true` と併用) |

```bash
ros2 launch minicar_sim sim.launch.py use_lidar:=true use_camera:=true rviz_config:=sim_view.rviz
```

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
| VL53L0X が一部だけ動く | XSHUT の配線ミス。起動順序でアドレスを振っているので D2〜D5 を確認 (D6/D9 は v3.1 で空きピン) |
| 車が全く動かない | `ros2 topic echo /vehicle_status` で `armed` と `failsafe` を確認。`failsafe: true` なら指令が届いていない |
| 車が起動直後に暴れる | `hw_params.yaml` の `throttle_neutral_us` がずれている |
| `/lane_info` が常に `valid: false` | BEV 未較正か床色閾値。`debug_view:=true` で確認 |
| ビルドで `minicar_msgs` が見つからない | `rebuild.sh` でクリーンビルド |
| 周回がカウントされない | `lap_length_m` と `course_direction` を確認 |
