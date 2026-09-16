# Unity 描画 — 合成カメラを Unity で描く

`vehicle_sim` の物理・LiDAR・ToF・IMU はそのままにして、**カメラ画像だけ**を
Unity で描く (照明・材質・影・3D の標識)。制御スタックからは何も変わらない
(`/camera/image_raw` の発行者が vehicle_sim から Unity に替わるだけ)。

```
vehicle_sim ──/sim/render_state──▶ ros_tcp_endpoint ──TCP──▶ Unity (MinicarSim)
 (物理 100Hz)   姿勢・矢印・他車・sim時間                        │ 姿勢どおりにカメラを置いて描画
     ▲                                                          ▼
     └──────── /camera/image_raw (bgr8 320x216 30Hz) ◀── ros_tcp_endpoint
               → arrow_detector / lane_detector / /camera/brightness
```

- 物理を Unity に移さない理由: 車両モデルの誤差 (舵の実現率・μ・タイヤ径) は
  PhysX に替えても消えず、300 周の検証済みモデルを捨てることになる (設計記録 M9)。
- カメラ幾何 (解像度・画角・取付高さ・ピッチ・上部クロップ・レート) は `sim.yaml`
  から書き出すので、OpenCV 描画と同じ。`arrow_detector` の `focal_px` と
  `bev_sim.yaml` はそのまま使える。**実機の 222° 魚眼ではない** (ピンホール 120°)。

## 構成 (PC のみ。Jetson には不要)

| もの | 場所 |
|---|---|
| Unity Editor 6000.0.83f1 | `~/Unity/Hub/Editor/6000.0.83f1` |
| Unity プロジェクト | `unity/MinicarSim` (ROS-TCP-Connector v0.7.0, 定義シンボル `ROS2`) |
| ROS 側の中継 | `~/ros2_unity_ws` (ROS-TCP-Endpoint 0.7.0 / main-ros2) |
| コースの書き出し | `minicar_sim/scripts/export_unity_course.py` → `Assets/StreamingAssets/course.json` |
| プレイヤーのビルド | `unity/build_player.sh` → `unity/MinicarSim/Build/MinicarSim.x86_64` |

`course.py` か `sim.yaml` を変えたら `unity/build_player.sh` を再実行する。

## 起動

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source ~/minicarbattle2026/jetson/ros_ws/install/setup.bash
source ~/ros2_unity_ws/install/setup.bash
ros2 launch minicar_sim sim.launch.py use_lidar:=true use_camera:=true camera_backend:=unity \
     narrow_divider:=false arrow_dir:=center qualify_laps:=10
```

別端末で (同じ source の後) `ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true"`。

- Unity のウィンドウ: 追従視点 + 左下にセンサカメラ画像。**C キー**でセンサ画像を全画面。
- 分割 sim (PC/Jetson) でも同じ引数を `sim_host.launch.py` に渡せばよい。
  Jetson 側は `use_camera:=true` を揃えるだけ (Unity のことは知らない)。
- エディタの Play で繋ぐとき (スクリプトを直しながら見る): `unity_player:=none` で
  プレイヤーを起動せず、Unity Hub からプロジェクトを開いて `Assets/Scenes/Minicar.unity` を Play。
- プレイヤーのログ: `~/.ros/log/minicar_unity_player.log`

## 描いているもの / 近似

| 対象 | 実装 | 出典・注意 |
|---|---|---|
| 壁 | 高さ 89mm・厚み 19mm の赤白板 (板ごとの色) | ★△3 p.34 では**床から 30mm 浮いて上端 120mm**。未反映 (vehicle_sim と同じ 0〜89mm) |
| 床 | パンチカーペット (粒状ノイズ) + 会場の床 | 明るさは OpenCV 描画 (平均 ≈ 95) に合わせた |
| ④人工芝・滑り板、⑦マット、②坂道 | 色と質感の違う床材 | ②は**平ら** (段差・勾配は描かない。物理も sim 側の勾配モデルのみ) |
| ①トンネル | 南・北・東を暗幕 (高さ 133cm)、西の出入口に垂れ幕 (開口 38cm)、**天井も暗幕**、中の床と壁は暗い材質 | ★△3 p.25-26 は「上部 OPEN」。暗幕の中を暗くするため天井を覆った近似 (見た目優先)。中が暗いので zone_estimator が TUNNEL を検出する |
| ③ライトかく乱 | 十字の SUS 材 + 点光源 (7 色・2 秒ごと、明滅は sim 時間基準) | 実物のミラーボール型の光の模様は無い |
| ⑥矢印信号 | 96×16 ドットの LED テクスチャ + 門型フレーム、背面は黒 | 図柄・色は vehicle_sim と同じ。△3 p.30 の写真の色 (左青/右紫/中緑) とは違う |
| ⑧駐車枠 | 幅 5cm の色テープ枠 | |
| 自車 | 濃紺メタリックのクーペボディ・ガラス・リアウイング・ライト・屋根のセンサマスト。タイヤは回転・前輪は舵角ぶん切れる。旋回でロール、加減速でピッチ | 試走会場の動画を参考にした見た目。後軸中心 = base_link。ロール量は実測ではない。センサカメラには写さない |
| 他車 | 白いクーペ (`spawn_opponent:=true`) | |

画像ノイズ・レンズ歪み・露出変化・モーションブラーは入れていない。

## 2 台レース (青 vs 黄)

```bash
./unity/race2.sh 10      # 周回数。Ctrl-C で全部止まる
```

- 青 = MPPI (ROS_DOMAIN_ID 81、Unity のカメラ画像を使う)、黄 = Pure Pursuit (ドメイン 82、カメラなし)。
  それぞれ vehicle_sim + 車両スタック一式を別ドメインで動かし、`race_relay.py` が黄の姿勢を
  青のドメインへ `/sim/rival_state` として転送する。
- スタートは同じ中心線上に縦並び (黄が青の 2.0 m 前。`YELLOW_AHEAD_M` / 起動引数 `start_offset_m`)。
  周回は各車が自分のスタートから累積ヨーと距離で数えるので、タイム比較は公平。
  横並び (`start_lateral_m`) はすぐ同じ走行線に合流して重なるのでやめた。
- ゴール後は 2 台とも周回判定の位置付近で止まるので、そこでは重なることがある。
- スタート合図は `race_start.py` が両ドメインへ同時に送る (別々の `ros2 topic pub` だと到着が 2.7 秒ずれた)。
- **ゴースト対戦**: 相手の車は互いのセンサに写らず、接触もしない。
- Unity: 右上に走行距離・速度・先頭と差。**V キー**で視点 (青 → 黄 → 俯瞰)。
- ログ: `~/.ros/log/race2_{blue,yellow,relay,unity}.log`
- 終了: Ctrl-C (または `kill -TERM`)。Unity を TERM で閉じてから ROS を止めるので、録画中でも mp4 が閉じる。
  ★ バックグラウンドで起動した場合、非対話 bash は SIGINT を無視するので `kill -TERM` を使う。
- 結果 (各 10 周・1 本ずつ・ばらつき未評価): 青 138.06 / 黄 146.99 s (黄が lane_follow 中にスタック→+5s)、
  同期スタート後は 黄 134.64 / 青 138.77 s (両者 手動復帰 0)。

## 録画 (軽い・カクつかない)

デスクトップを `x11grab` で撮ると、Wayland (Unity は XWayland) で黒画面やカクつきが出る。
Unity が描いた画面をそのまま ffmpeg (libx264 ultrafast) へ流して録画する。

```bash
sudo apt install -y ffmpeg                          # 初回のみ
RECORD=~/Videos/race.mp4 ./unity/race2.sh 10        # 2 台レースを録画
# 単体: MinicarSim.x86_64 ... -record ~/Videos/run.mp4 -recordfps 30 -recordwidth 1280
```

- 画面 (追従視点 + HUD + センサ画像) を実時間どおりに記録する。描画が遅れた区間は直前のフレームを複製。
- 断片化 mp4 なので、途中で止めてもそこまでは再生できる。
- 1 周だけ切り出すとき: 周回の時刻は `~/.ros/log/race2_blue.log` の `LAP n 完了` (壁時計)。
  動画の 0 秒 = 録画開始 ≒ (mp4 の更新時刻 − フレーム数/fps)。例:
  `ffmpeg -ss 64.52 -i race.mp4 -t 13.81 -c:v libx264 -crf 20 lap5.mp4` (誤差 1 秒未満)
- 見た目の確認用に `-shotdir <dir> -shotinterval <秒>` で画面を PNG 保存できる。
- 画面は GPU 上で幅 1280 (`RECORD_WIDTH`) に縮めてから取り出す。フル解像度 (1850x1016) だと
  センサ画像の配信が 30→21 Hz に落ちた。1280 幅では 29.4 Hz、走行中の動画は実効 26〜29 fps。
