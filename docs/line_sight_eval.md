# 線に沿った見通し・位置の確かさ・決勝用の変更の評価手順 (2026-12-31)

**状態**: 実装済み。全ノードをつないだ sim (Mac、ROS なし。`jetson/ros_ws/tools/sim_noros/`) と、11/8 予選 8 走行の記録の再生で確かめた。
本物の ROS 2 (Humble、arm64 の Ubuntu 22.04、Mac の上のコンテナ) でも走らせた。**Jetson での計算時間と実車は未確認。** どの切り替えも、付けなければ動きは変わらない
(sensor_fusion は予選 8 走行の再生で、変更前と出力が一致)。例外は 2 つ: 位置を見失った時の探し直しが全方向になる。Nano の USB を名前で探す。

## 切り替え (race.launch.py / sim.launch.py 共通)

| 引数 | 働き |
|---|---|
| `line_sight:=true` | 速さの上限を、車の正面ではなく走る線に沿った空きで決める。位置が怪しい間は今までの見方に戻る。地図照合を 1 秒 8 回にする。cmd_arbiter の前方の上限も同じ空きを使う (強制ブレーキは今までどおり独立) |
| `grid_motion_comp:=true` | LiDAR の点を、測った時の車の位置から今の位置へずらす |
| `pose_speed_err:=0.07` | 車輪の距離の誤差。後輪センサを測った値を入れる。センサなしは 0.14 |
| `steer_tau_s` | **付けない** (m05real の 0.22 のまま)。0.12 を勧めていたのは誤り。部分だけの計算では良く見えたが、全ノードをつなぐと近道で壁に当たり、3 本中 1〜3 本が完走できなかった |
| `final_cars:=true` | 決勝用。他の車を避ける、近道がふさがっていたら外周へ (`route_name:=next_near` のとき)、向かってくる車を A1M8 で見つける |
| `route_name:=next_near` / `next_outer` | 後ろ車軸の中心で引き直した近道の線 (28.0 m) / 外周の線 (36.7 m)。`lap_length_m` も合わせる |

線は後ろ車軸の中心が通る道で、LiDAR の取り付け位置は決まっていないので仮。sim は、車と計算の両方が「LiDAR = 後ろ車軸の位置」(0) でそろっているので、そのまま走れる。
**実車では、決まった位置を `fusion.yaml` の `lidar_mount_x_m` (後ろ車軸から前へ) に入れてから走る。0 のままだと、線から前後にずれて曲がる。** 位置が決まったら線も引き直す。

## 1. ROS なしの sim (Mac などの PC)

```bash
python3 jetson/ros_ws/tools/sim_noros/eval.py --seeds 5
```

結果 (2026-12-31、最高 3 m/s、3 周 x 5 本、実車の実測の車 m05real、A1M8 + 後輪センサ)。接触・復帰はどれも 0。

| 線 | 設定 | 完走 | 1 周 (2・3 周目) | 壁とのすき間の最小 |
|---|---|---|---|---|
| 近道 | 今まで | 5/5 | 12.3〜12.8 秒 | 4〜9 cm |
| 近道 | 線に沿った見通し | 5/5 | 10.7〜11.0 秒 | 3〜9 cm |
| 外周 | 今まで | 5/5 | 14.7〜15.1 秒 | 15〜17 cm |
| 外周 | 線に沿った見通し | 5/5 | 13.1〜13.2 秒 | 12〜17 cm |

ずれを入れた確認 (各 2 本。舵の遅れは近道 3 本):

| 入れたずれ | 線に沿った見通しの結果 |
|---|---|
| 車輪の距離 -14 % / -7 % / +7 % | すべて完走、接触 0 |
| スタートの横ずれ 8 cm、LiDAR の傾き 1 度 | すべて完走、接触 0 (傾き 1 度では外周の位置のずれが 40 cm) |
| 舵の遅れ +0.05 秒 | 完走。近道の開口 (6.7, 3.1) ですき間 1〜5 cm |
| 舵の遅れ -0.05 秒 | 完走。近道の (7.3, 4.4) で壁に触れる (今までの設定でも同じ) |
| 計算時間 1.5 倍 (MPPI 20 ms、融合 12 ms) | すべて完走、接触 0 |
| 計算時間 2.5 倍 (MPPI 33 ms、融合 20 ms) | 完走するが接触が出る。今までの設定より悪い |

**余裕を持たせる案で採らなかったもの**: 開口の後 (6.4,2.9)〜(7.9,4.6) だけ 1.6・1.8・2.0 m/s に抑える (`speed_zones`)。すき間は変わらず、遅くなるだけだった。車が曲がれる限界で決まっている。

## 1b. 本物の ROS 2 の sim (Mac の上のコンテナ)

結果 (2026-12-31、最高 3 m/s、3 周、1 本ずつ実行)。全ノードが毎回起動し、すべて完走、復帰 0:

| 線 | 設定 | 本数 | 1 周 (2・3 周目) | 壁に触れた本数 |
|---|---|---|---|---|
| 近道 | 今まで | 2 | 12.6〜12.9 秒 | 0 |
| 近道 | 線に沿った見通し | 5 | 10.7〜11.0 秒 | **3** (4 回。どれも (7.3, 4.45)、壁に向かう速さ 0.1〜0.5 m/s。止まらず走り続けた) |
| 外周 | 今まで | 2 | 14.7〜14.9 秒 | 0 |
| 外周 | 線に沿った見通し | 4 | 12.9〜13.1 秒 | 0 |

- タイムは ROS なしの sim とほぼ同じ。近道の接触は ROS なしの sim では 0 で、**ROS なしの sim は近道のすき間を甘く見る**
- MPPI の計算は 95 % で 1.6〜2.8 ms。Mac の値なので、Jetson の速さの目安にはならない
- 2 本同時に流すと計算が 50〜200 ms 止まり、今までの設定でも壁に当たった。その結果は使っていない。必ず 1 本ずつ流す

動かし方 (Docker Desktop の代わりに colima でよい):

```bash
brew install colima docker docker-buildx
```

```bash
colima start minicar --cpu 6 --memory 4 --disk 15 --vm-type vz --mount-type virtiofs --mount "$PWD:w"
```

```bash
docker build -t minicar-sim:humble docker
```

```bash
docker run -d --name m26sim --shm-size 512m -v "$PWD:/ws" -v m26_build:/ws/jetson/ros_ws/build -v m26_install:/ws/jetson/ros_ws/install -v m26_log:/ws/jetson/ros_ws/log minicar-sim:humble sleep infinity
```

```bash
docker exec m26sim /entrypoint.sh ./jetson/scripts/build.sh
```

```bash
docker exec -w /ws/jetson/ros_ws/tools/sim_noros m26sim /entrypoint.sh python3 ros_eval.py --line near --case 2
```

## 2. Jetson 1 台の sim

確かめるのは 2 つ: 全ノードが起動するか、計算が間に合うか。RViz・カメラ・Unity は実車に無い負荷なので動かさない。

```bash
ros2 launch minicar_sim sim.launch.py rviz:=false use_lidar:=true vehicle:=m05real wheel_sensor:=rear_ir throttle_map:=esc real_fwd_gain:=10.5 real_fwd_offset:=0.075 real_v_max:=3.6 rpm_model_max_throttle:=0.38 mode:=qualify route_name:=next_near lap_length_m:=28.0 v_max:=3.0 grid_motion_comp:=true line_sight:=true pose_speed_err:=0.07
```

起動からスタート・採点までを一息で行うなら `python3 jetson/ros_ws/tools/sim_noros/ros_eval.py --line near --case 2` (計算時間も出る)。

手で動かすときは、別の端末でスタート:

```bash
ros2 topic pub -1 /run std_msgs/Bool "data: true"
```

`throttle_map` から `rpm_model_max_throttle` までの引数を抜くと、0.6〜0.9 m/s で頭打ちになる。
外周は `route_name:=next_outer lap_length_m:=36.7 use_shortcut:=false`。今までの設定は、最後の 3 つの引数を付けない。

合格: 接触 0・復帰 0 で、今までの設定より速い。MPPI の計算が 95 % で 20 ms 以内 (`solve_p95_limit_ms`)。
`v_max` を 3 より上げるにはスロットルの上限 0.38 (最高 3.2 m/s) も上げる必要がある。

## 3. 決勝の場面

2 の引数に `mode:=final final_cars:=true` を足す。ROS なしの sim で、相手の車を置いた結果 (各 1 本、45 秒):

| 場面 | 結果 |
|---|---|
| 近道の開口 (6.9, 3.2) に止まった車 | 外周へ回って接触 0 (今までは接触 5 回) |
| 遅い先行車、短い逆走車 | 車との接触 0。逆走車のあと壁に 2 回触れ、1 周 18.5 秒 |
| コースの途中・⑤狭い道に止まった車 | **直っていない。** 0.7 m/s ほどで追突するか、後ろで長く止まる。追突の後、位置が 1.2 m ずれたまま「確か」と判定した場面もある |

## 4. 実車

机上: `ls /dev/serial/by-id/` に A1M8 と Nano が 1 つずつあり、`arduino_bridge` が Nano を開くこと。
走行: 2 と同じ順で、`v_max:=1.0` から 0.5 ずつ上げる。先に後輪センサの誤差を測り、`pose_speed_err` に入れる。

## 分かっている弱点

- 近道の線は、開口のあとの右曲がりで車の限界 (曲率 1.24) いっぱいを使う。余裕を持たせた線 (1.08・1.00) も試したが、舵が遅い車で完走できなくなったので採らない
- 起動直後の数秒、位置が 2.4 m 飛んで戻ることがある。起動から 3 秒以上待ってスタートする
- 曲がった先の、壁に隠れた物は見えない。見えてから止まれる速さにはなっていない場面がある
- コースの途中に止まった車がいると、動いている車と見誤って後ろで止まり続ける (前からある弱点)
- 向かってくる車: 自車も相手も 3 m/s だと、計算で 40 回中 29 回、出会う 0.2 秒前 (中央値)。よけるには遅い。2 m/s どうしで 36 回、0.5 秒前。予選の記録 410 秒で誤りは 0 回
