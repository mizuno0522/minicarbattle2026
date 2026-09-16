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

- Unity のウィンドウ (既定 `-layout rviz`): **RViz の `sim_view.rviz` と同じ表示仕様**。
  左 = 車載カメラ画像 (上部クロップ後) / 右 = 真上からのコース全景 + 速度色の走行軌跡 + 速度の凡例バー。
  速度色 (青→緑→赤、2.5 m/s で赤)・軌跡の点間隔 0.03 m・最大 700 点・凡例の位置は `sim.yaml` の `sim_viz` から書き出して同じ値を使う。
  **占有格子** (`/fusion/local_map`) も重ねる: 自車は sim_viz と同じ色 (占有=赤紫 / 空き=薄い水色)、
  2 台レースの黄は `race_relay.py --msg grid` で `/sim/rival_local_map` に転送し、占有=黄 / 空き=薄い黄。
  格子は stamp に最も近い時刻の車体姿勢で世界座標に置く。
  全景ではトンネル天井・ライト架台などを描かず (床と軌跡が見えるように)、会場の床も描かない (RViz と同じ暗い背景)。
- キー: **L** レイアウト切替 (RViz 表示 ⇔ 追従視点) / **C** センサ画像を全画面 / **V** 追従視点の対象 (青→黄→俯瞰)。
  追従視点で起動するなら `-layout chase`。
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

## 画面の見方 (既定 = RViz と同じ表示)

| 位置 | 内容 | 定義元 |
|---|---|---|
| 左 | 車載カメラ画像。2 台レースでは上 = 青 (`/camera/image_raw` として配信)、下 = 黄 (表示専用) | `sim.yaml` のカメラ諸元 |
| 右 | 真上からのコース全景 (右 = +x、上 = +y、暗い背景) | `course.py` |
| 右 | 速度色の走行軌跡 (青→緑→赤、2.5 m/s で赤、0.03 m ごと・最大 700 点) と凡例バー (x = −0.75 m) | `sim.yaml` の `sim_viz` |
| 右 | 占有格子: 青 = 赤紫 / 薄い水色、黄 = 黄 / 薄い黄 | `/fusion/local_map` |
| 右上 | 2 台の走行距離・速度・先頭と差 | `/sim/render_state` の `distance` |

全景ではトンネル天井・ライト架台・会場の床を描かない (床・軌跡・格子を隠さないため)。
表示の文字は英数字 (Linux の Unity 標準フォントに日本語グリフが無い)。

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
- **ゴースト対戦**: 相手の車は LiDAR・ToF・物理には存在せず、接触もしない。
- 車載カメラ: 左パネルに青 (上・配信する `/camera/image_raw`) と黄 (下・表示専用) を並べる。
  **カメラには相手の車を写す** (前の車が見える)。★青の画像は青の制御スタックに入るので、
  「カメラには車が見えるが LiDAR には居ない」食い違いになる。センサ入力を揃えたいときは
  `UNITY_ARGS="-camghost" ./unity/race2.sh`。
- Unity: 右上に走行距離・速度・先頭と差。**V キー**で視点 (青 → 黄 → 俯瞰)。
- ログ: `~/.ros/log/race2_{blue,yellow,relay,unity}.log`
- 終了: Ctrl-C (または `kill -TERM`)。Unity を TERM で閉じてから ROS を止めるので、録画中でも mp4 が閉じる。
  ★ バックグラウンドで起動した場合、非対話 bash は SIGINT を無視するので `kill -TERM` を使う。
- 結果 (各 10 周・1 本ずつ・ばらつき未評価): 青 138.06 / 黄 146.99 s (黄が lane_follow 中にスタック→+5s)、
  同期スタート後は 黄 134.64 / 青 138.77 s (両者 手動復帰 0)。
  5 周 × 4 本 (表示を変えながら録画): 黄 67.26〜67.81 / 青 68.41〜69.16 s、全て手動復帰 0。
  差のほとんどは 1 周目 (青が約 1 秒遅い)、2 周目以降のペースはほぼ同じ。
- 相手の占有格子は `race_relay.py --msg grid` で `/fusion/local_map@82` → `/sim/rival_local_map@81` に転送する
  (race2.sh が起動。ログ `race2_relay_grid.log`)。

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
