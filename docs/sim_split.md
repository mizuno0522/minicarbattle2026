# 分割 sim — PC をシミュレータ、Jetson を車両にして Ethernet で繋ぐ

Jetson 1 台で `sim.launch.py` を回すと、物理 100 Hz・LiDAR レイキャスト・
合成カメラ・RViz の負荷が制御スタックと CPU を取り合い、制御周期が
満たせなくなる (設計記録 M8「描画は実車に無い負荷」)。
**実車に無い負荷を PC へ追い出し、Jetson には実車と同じノードだけを載せる**。

```
┌──────── PC (Ubuntu 22.04 / x86) ────────┐   Ethernet    ┌──────── Jetson Orin Nano ────────┐
│ sim_host.launch.py                       │   直結 1GbE   │ vehicle_stack.launch.py          │
│   vehicle_sim  物理100Hz・センサ合成      │ ─ /scan ────▶ │   sensor_fusion / route_guide    │
│   sim_viz, rviz2                         │ ─ /odom, TF ▶ │   local_planner / mppi / PP      │
│                                          │ ─ /imu/* ───▶ │   cmd_arbiter / 各コントローラ    │
│                                          │ ─ /sensors/*▶ │   race_manager / BT / lap_counter│
│                                          │ ◀ /actuator_cmd                                  │
│ 192.168.0.20                             │               │ 192.168.0.15                     │
└──────────────────────────────────────────┘               └──────────────────────────────────┘
```

ノードの分け方は `sim.launch.py` と同一 (中身は 2 つの include)。
**1 台構成 (`sim.launch.py`) は Jetson でも PC でもこれまでどおり使える。**

| 用途 | 起動 | `sim_link_env.sh` |
|---|---|---|
| 1 台で簡易確認 (Jetson / PC) | `ros2 launch minicar_sim sim.launch.py` | **source しない** |
| 分割 sim (制御周期の評価) | PC: `sim_host.launch.py` ／ Jetson: `vehicle_stack.launch.py` | 両方で source |

---

## 1. PC 側の準備 (初回のみ)

PC (Ubuntu 22.04 / x86) に ROS 2 Humble を入れる。1〜3 章 (ROS・有線 IP・chrony サーバ)
は `install_sim_host.sh` がまとめて行う (何度実行してもよい)。

```bash
sudo ~/minicarbattle2026/jetson/scripts/install_sim_host.sh      # 有線 NIC 名が違えば引数で (既定 enp5s0)
```

```bash
# ビルドは一般ユーザーで
source /opt/ros/humble/setup.bash
cd ~/minicarbattle2026 && ./jetson/scripts/build.sh
```

★ この PC で踏んだ落とし穴 (スクリプトとビルドで対処済み):

| 症状 | 原因 | 対処 |
|---|---|---|
| `apt install ros-humble-desktop` が「壊れた変更禁止パッケージ」(qtbase5-dev 等) | apt に **jammy-updates** が無く、導入済みライブラリ (updates 版) と -dev (無印版) の版が合わない | スクリプトが `/etc/apt/sources.list.d/jammy-updates.list` を追加 |
| ビルドで `module 'em' has no attribute 'BUFFERED_OPT'` | `~/.local` に pip の **empy 4.x** があり apt の 3.x を上書き | `PYTHONNOUSERSITE=1` (build.sh / rebuild.sh / sim_link_env.sh が設定) |
| `import cv2` が `numpy.core.multiarray failed to import` | `~/.local` に pip の **numpy 2.x** | 同上。**手で ros2 を叩く端末では `export PYTHONNOUSERSITE=1` を先に** |
| RViz2 に占有格子 (FusionGrid) が出ない | AMD/Mesa で RViz2 の Map 表示のシェーダ (`indexed_8bit_image`) がリンクに失敗 | `sim_viz` が同じ格子をマーカーで描く (`/sim/markers` の `fusion_grid`) |

`~/.local` の pip パッケージは他のプロジェクトで使っている可能性があるので消していない。

> PC のワークスペースは Jetson と**同じコミット**にすること。
> `minicar_msgs` の定義が食い違うと、トピックは見えるのにメッセージが届かない、
> または壊れた値で届く (Humble は型の中身を照合しない)。

## 2. 有線の IP (初回のみ)

Jetson は docs/setup.md 5 章の LiDAR 用設定 (`192.168.0.15/24`) を**そのまま使う**。
分割 sim 中は LiDAR を sim が合成するので、実 LiDAR は繋がなくてよい
(後で実機 LiDAR と同居させるならスイッチを挟めば同じサブネットで共存できる)。

```bash
# [PC] 有線 NIC (enp5s0) に固定 IP
sudo nmcli con add type ethernet ifname enp5s0 con-name sim_link ip4 192.168.0.20/24
sudo nmcli con up sim_link
```

```bash
# [PC] 疎通 (Jetson 側に lidar 接続が up していること)
ping -c 3 192.168.0.15
```

## 3. 時刻同期 (初回のみ) — ★省略不可

鮮度判定はメッセージの **stamp (PC の時計)** と **受信側 (Jetson) の時計**を比べる。
閾値は `max_age_map_s` 0.20 s、`max_age_route_s` 0.30 s など。
時計が 0.2 s ずれるだけで格子や経路が全部「古い」と捨てられ、
MPPI が不健全扱いで Pure Pursuit へ縮退する ── **制御が悪いように見えるが原因は時計**、
という誤診になる。PC を時刻源にして chrony で合わせる。

```bash
# [PC] サーバ側。上流 NTP が無くても自分の時計を配る
sudo tee /etc/chrony/conf.d/sim_link.conf > /dev/null <<'EOF'
allow 192.168.0.0/24
local stratum 8
EOF
sudo systemctl restart chrony
```

```bash
# [Jetson] クライアント側。systemd-timesyncd は chrony 導入で止まる
sudo apt install -y chrony
sudo tee /etc/chrony/conf.d/sim_link.conf > /dev/null <<'EOF'
server 192.168.0.20 iburst prefer minpoll 0 maxpoll 4
makestep 0.1 -1
EOF
sudo systemctl restart chrony
```

```bash
# [Jetson] 192.168.0.20 の行頭が ^* になり、System time が数十 µs〜1 ms 程度なら OK
chronyc sources
chronyc tracking
```

## 4. 起動 (毎回)

ros2 を叩く**全ターミナル**で、PC・Jetson とも:

```bash
source /opt/ros/humble/setup.bash
source ~/minicarbattle2026/jetson/ros_ws/install/setup.bash
source ~/minicarbattle2026/jetson/scripts/sim_link_env.sh     # PYTHONNOUSERSITE=1 もここで入る
#  → sim_link: IP=192.168.0.xx ROS_DOMAIN_ID=42 RMW=rmw_fastrtps_cpp
```

```bash
# [Jetson] レースと同じく最大性能
sudo nvpmodel -m 0 && sudo jetson_clocks
```

```bash
# [PC] シミュレータ (先に立ててよい。/actuator_cmd が来るまで車は止まっている)
ros2 launch minicar_sim sim_host.launch.py use_lidar:=true narrow_divider:=false arrow_dir:=center
```

```bash
# [Jetson] 車両スタック
ros2 launch minicar_sim vehicle_stack.launch.py mode:=qualify
```

```bash
# [Jetson] 接続点検 → 問題なければスタート
./jetson/scripts/check_sim_link.sh 192.168.0.20
ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true"
```

> sim では `/run` を **数回** 送る。`-1` (1 回だけ) は race_manager / BT がまだ購読して
> いないタイミングに当たると車が一度も動かない (benchmark.py と同じ理由)。

### ★両側で揃える引数

| 引数 | PC (`sim_host`) | Jetson (`vehicle_stack`) | 食い違うと |
|---|---|---|---|
| `use_camera` | ○ | ○ | 画像が来ない / 誰も読まない画像を 4.6 MB/s 流す |
| `camera_lane` | ○ | ○ | `/lane_info` が 2 重に出る / 誰も出さない |
| `use_shortcut` | ○ | ○ | sim のコースと route_guide の参照線が別物になる |

片側だけの引数: PC は `use_lidar` `spawn_opponent` `inject_stuck_at_s` `arrow_dir`
`narrow_divider` `rviz` `viz` `rviz_config` `camera_backend` `unity_player` `start_offset_m` `start_lateral_m`、
Jetson は `mode` `use_mppi` `qualify_laps` `fusion`。

予選ベンチ (`scenarios.yaml`) の条件に合わせるなら:

| シナリオ | PC | Jetson |
|---|---|---|
| qualify_nocam | `use_lidar:=true narrow_divider:=false arrow_dir:=center` | `qualify_laps:=99` |
| qualify_full | 上 + `use_camera:=true` | 上 + `use_camera:=true` |
| qualify_tof | `use_camera:=true narrow_divider:=false arrow_dir:=center` | `use_camera:=true` |

## 5. 何が測れて、何が測れないか

- **測れる**: Jetson 上の MPPI solve 時間・各ノードの周期 (G1 合格線2「他ノード ≥ 29.5 Hz」)。
  sim・描画が PC に移るので、1 台構成より**実車に近い** CPU 負荷になる。
- **実車より軽い**: 実車では Jetson 上で動く `arduino_bridge`・`camera_node`
  (JPEG エンコード)・`mpu9250_node`・`imu_filter_node`・`odometry_node`・
  **rosbag 録画** がここには無い。S5 の本判定 (録画有効で 29.5 Hz) の代わりにはならない。
  近づけたいときは Jetson で `ros2 bag record -a -x '^(/camera/image_raw|/.*/debug_image|/parameter_events)$'`
  を並行して回す (race.launch.py と同じ除外)。
- **実車より重い/遅い**: センサ系が Ethernet を往復する (1GbE 直結で往復 1 ms 未満)。
  `use_camera:=true` だと生画像 320×240 が 20 Hz で流れ、Jetson 側で受信・デシリアライズの負荷が乗る。
- **タイムの採点**は sim 時間 (`/sim/time`) で行う点は 1 台構成と同じ。
  PC の物理は実時間に張り付くので、1 台構成で起きていた「シムが実時間から遅れる」は解消する。
- `benchmark.py` / `tools/sweep/*` は 1 台構成 (`sim.launch.py`) 専用のまま。

## 6. つまずきどころ

| 症状 | 原因と対処 |
|---|---|
| `ros2 topic list` に相手のトピックが出ない | `sim_link_env.sh` を source していないターミナルがある / `ROS_DOMAIN_ID` 不一致 / ファイアウォール (`sudo ufw status`。有効なら `sudo ufw allow from 192.168.0.0/24`) |
| トピックは見えるが `ros2 topic echo` で何も来ない | ワークスペースのコミット違い (`minicar_msgs` の定義不一致)。PC と Jetson で `ros2 interface show minicar_msgs/msg/DriveCommand` を比べる |
| MPPI がすぐ PP に縮退、`n_dropped` が増える | 時計ずれ。`chronyc tracking` の System time を確認 |
| `sim_link_env.sh` が「有線 IP が見つかりません」 | ケーブル未接続でリンクが DOWN。`nmcli con up sim_link` / `nmcli con up lidar` |
| Jetson 1 台に戻したら何も通信しない | そのターミナルで `sim_link_env.sh` を source している。新しいターミナルを開く |
