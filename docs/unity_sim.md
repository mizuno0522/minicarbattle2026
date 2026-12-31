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
| プレイヤーのビルド | `unity/build_player.sh` → `unity/MinicarSim/Build/MinicarSim.x86_64` (Mac では `MinicarSim.app`。`docker/README.md`) |

`course.py` か `sim.yaml` を変えたら `unity/build_player.sh` を再実行する。

## 起動

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source ~/minicarbattle2026/jetson/ros_ws/install/setup.bash
source ~/ros2_unity_ws/install/setup.bash
ros2 launch minicar_sim sim.launch.py use_lidar:=true use_camera:=true camera_backend:=unity \
     narrow_divider:=true arrow_dir:=center qualify_laps:=3
```

別端末で (同じ source の後) `ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true"`。

- Unity のウィンドウ (既定 `-layout aic`): **自動運転 AI チャレンジのシミュレータと同じ表示仕様**
  (下の「画面の見方」)。`-layout rviz` で従来の RViz と同じ表示、`-layout chase` で追従視点。
- `-layout rviz`: **RViz の `sim_view.rviz` と同じ表示仕様**。
  左 = 車載カメラ画像 (上部クロップ後) / 右 = 真上からのコース全景 + 速度色の走行軌跡 + 速度の凡例バー。
  速度色 (青→緑→赤、2.5 m/s で赤)・軌跡の点間隔 0.03 m・最大 700 点・凡例の位置は `sim.yaml` の `sim_viz` から書き出して同じ値を使う。
  **占有格子** (`/fusion/local_map`) も重ねる: 自車は sim_viz と同じ色 (占有=赤紫 / 空き=薄い水色)、
  2 台レースの黄は `race_relay.py --msg grid` で `/sim/rival_local_map` に転送し、占有=黄 / 空き=薄い黄。
  格子は stamp に最も近い時刻の車体姿勢で世界座標に置く。
  全景ではトンネルの骨組み・ライト架台などを描かず (床と軌跡が見えるように)、会場の床も描かない (RViz と同じ暗い背景)。
- キー: **L** レイアウト切替 (AI チャレンジ風 → RViz 表示 → 追従視点) / **C** センサ画像を全画面 /
  **V** AI チャレンジ風では画面構成 (上下 2 段 → 追従のみ → カメラのみ)、追従視点では対象 (青→黄→俯瞰) /
  **Esc** 結果画面で終了。
- 分割 sim (PC/Jetson) でも同じ引数を `sim_host.launch.py` に渡せばよい。
  Jetson 側は `use_camera:=true` を揃えるだけ (Unity のことは知らない)。
- エディタの Play で繋ぐとき (スクリプトを直しながら見る): `unity_player:=none` で
  プレイヤーを起動せず、Unity Hub からプロジェクトを開いて `Assets/Scenes/Minicar.unity` を Play。
- プレイヤーのログ: `~/.ros/log/minicar_unity_player.log`

## 立体の会場・車・音 (✎ 2026-12-27、jetracer_sim から移植)

どれも**見た目と音だけ**で、物理・壁との接触・LiDAR は変わらない。

```bash
ros2 launch minicar_sim sim.launch.py use_lidar:=true use_camera:=true camera_backend:=unity \
     venue:=$HOME/venue.ply car:=b787 rival_car:=ae86 rival2_car:=rx7
UNITY_ARGS="-force-vulkan -gsply $HOME/venue.ply -owncar b787" ./unity/race3.sh      # レースのスクリプトでは UNITY_ARGS で渡す
```

**Linux で立体の会場を描くには Vulkan が要る。** プレイヤーは既定では OpenGL Core で起動し、OpenGL では会場を描けない。
`venue:=` を付けた launch は `-force-vulkan` を自動で渡す。`UNITY_ARGS` やプレイヤーの直接起動では、自分で付ける。
付け忘れるとログに `[GsVenue] OpenGLCore では描けない` と出て、従来の見た目で動く。会場なしは従来どおり OpenGL。

| launch 引数 | Unity の引数 | 内容 |
|---|---|---|
| `venue:=<絶対パス>` | `-gsply` | 写真と図面から作った立体の会場 (.ply、約 130 MB)。空 (既定) なら従来の見た目。ファイルはリポジトリに入れていない |
| `venue_chase:=1` | `-gschase 1` | 追従視点にも立体の会場を描く (重い) |
| `car` / `rival_car` / `rival2_car` | `-owncar` / `-rivalcar` / `-rival2car` | `b787`・`nd`・`rx7`・`ae86` |
| `sound:=off` | `-sound off` | 787B を選ぶと鳴るエンジン音を消す。画面では [M] |

- 787B の音は、実機の Jetson 用に作った音 (`engine_synth.py` の `b787_live`、ブランチ `engine-sound-787b`) を写したもの (`EngineSynth787B.cs`)
- 立体の会場では、カメラ画像の色を JetRacer のカメラの実画像に合わせてある。**M-05 のカメラの色ではない** (M-05 は実画像が無い)。
  変えるときは `unity_realism.yaml` に `highlight_max` (0 より大きく)・`tint`・`tint_edge`・`veil`・`saturation`・`shutter_s` を書く
- カメラ画像の色が変わるので、`camera_lane:=drive` や画像の学習は、同じ設定どうしで比べる
- 描画の部品は `unity/gaussian-splatting` (UnityGaussianSplatting、MIT)。URP・HDRP 版での立体の会場は試していない
- ROS を使わない動画の書き出し: `-demorender <フォルダ>` (`DemoPlayer.cs`)。決勝の速さの走りは `minicar_sim/scripts/race_pace.py` で作る

### 規約の図面に合わせて直したもの (✎ 2026-12-27)

| 物 | 前 | 今 |
|---|---|---|
| ②坂道の切れ目 (仕切りの東西) | 5.95〜7.05 m | 6.41〜7.46 m (会場の値で走るなら `MINICAR_SLOPE_GAP="5.95,7.05"`) |
| L1/L2 の仕切りの先端 / ⑤の仕切りの西端 | 8.35 / 2.55 m | 8.103 / 3.104 m → ✎ 12-28 L1/L2 の先端は 8.00 m (記載チェーン 800) |
| 左の縦の仕切りの下端 (✎ 12-28) | y 2.375 m (下の外壁から 187.5 cm) | y 2.56 m (記載「206」)。下の斜め板は (2.42, 1.90)〜(1.70, 2.56) |
| 信号の門 | 高さ 155 cm・LED の下端 65 cm | 高さ 65 cm・幅 155 cm・LED の下端 40.5 cm、黒い板 30 cm |
| 信号の色 | シアン・マゼンタ・黄 | 青 (左)・紫 (右)・緑 (直進) |
| スタートライン | 2.56 / 4.36 / 6.16 m | 2.50 / 4.30 / 6.10 m (`start_offset_m` は 0.187 / 1.987 / 3.787) |

- `arrow_detector.py` も新しい色に合わせ、標識のまわりが黒い板であることを条件に足した。Unity のカメラ画像 1 周ぶん (3 方向 × 会場あり・なし) で、
  信号の手前 2 m の正解は 70〜92 %、取り違えは 0 枚。以前の検出器は新しい色の左右を読めない (正解 0 枚)
- `opponent_lap_s: 8.57` で、sim が出す相手は決勝の優勝車の速さで走る (`0` で以前の一定の速さ)
- 参照線 `route.yaml` は直した壁で引き直した。**実機もこの線と地図を使う**

## 描いているもの / 近似

- **実カメラ風の見た目** (2026-09-27〜、jetracer_sim から移植): `config/unity_realism.yaml` → course.json の `realism`。
  9/12 の会場の実画像から作ったカーペット・壁の赤白・環境光・周辺減光・ぼけ・自動露出・ノイズ・観戦者・床の白テープ・
  駐車枠の P1/P2/P3 のラベル・スタートライン 1/2/3・ミニマップの参照線 (route.yaml。✎ 2026-09-29 から描かない)。`enable: false` か
  `export_unity_course.py --no-realism` で従来の見た目に戻る。カメラの幾何 (320×240) と frame_id は M-05 のまま。
  ★配信するカメラ画像の見た目も変わるので、カメラを使う設定 (camera_lane・矢印) は従来と結果が変わりうる。
- 車体の見た目のロール・ピッチは実物並み (横 1 g で約 1.5°)。以前は 0.55°/(m/s²)・上限 6° で大きすぎた。

| 対象 | 実装 | 出典・注意 |
|---|---|---|
| 壁 | 高さ 89mm・厚み 19mm の赤白板 (板ごとの色)、床から 30mm 浮かせる (上端 119mm) | △3 p.34「床から 30mm・上端 120mm」どおり (vehicle_sim の wall_base_m 0.030 と同じ) |
| 床 | パンチカーペット (粒状ノイズ) + 会場の床 | 明るさは OpenCV 描画 (平均 ≈ 95) に合わせた |
| ④人工芝・滑り板、⑦マット、②坂道 | 色と質感の違う床材。②は黒 (スポンジシート + 黒のスロープ) で厚さ 10mm | ②の勾配は描かない (物理は sim 側の勾配モデルのみ)。△3 p.27 の色・段差 1cm どおり (✎ 2026-12-27/28) |
| ①トンネル | 暗幕 (高さ 133cm) を p.25 の上面図の形 (南・北 195cm、東の角 110cm の斜め、東 105cm) で張る。西の出入口は開口、**上部は OPEN**。中の床と壁は暗い材質 | △3 p.21・p.25-26 どおり (✎ 2026-12-28: 以前は長方形の箱で、天井と西の垂れ幕で覆っていた)。中が暗いので zone_estimator が TUNNEL を検出する |
| ③ライトかく乱 | 290cm の SUS 材 1 本 + 両端の脚、真ん中にミラーボール (高さ 40cm、縦仕切りから 95cm・上下の仕切りから 140cm)、床に赤・緑・青の光の点 (7 通り) | △3 p.28 どおり (✎ 2026-12-27 main 69c7752) |
| ⑥矢印信号 | 96×16 ドットの LED テクスチャ (左 青 / 右 紫 / 中 緑) を、高さ 65cm・幅 155cm の門に吊る。門は⑤の仕切りの東端から 10cm、柱の足元に 30cm の棒 | △3 p.30 どおり (✎ 2026-12-27 main 69c7752) |
| ⑧駐車枠 | 幅 5cm の色テープ枠 | |
| 自車 | 濃紺メタリックのクーペボディ・ガラス・リアウイング・ライト・屋根のセンサマスト。タイヤは回転・前輪は舵角ぶん切れる。旋回でロール、加減速でピッチ | 試走会場の動画を参考にした見た目。後軸中心 = base_link。ロール量は実測ではない。センサカメラには写さない |
| 他車 | 白いクーペ (`spawn_opponent:=true`) | |

画像ノイズ・レンズ歪み・露出変化・モーションブラーは入れていない。

## 画面の見方 (既定 = 自動運転 AI チャレンジ風 `-layout aic`)

参考にしたのは AI チャレンジのシミュレータの 2 台レース画面 (左右分割・P1/P2 パネル・円形ミニマップ・
カウントダウン・WINNER の結果表)。実装は `AicLayout.cs`。

| 位置 | 内容 | 定義元 |
|---|---|---|
| 画面 | 2 台レースは左 = P1 (青) / 右 = P2 (黄)。1 台なら全幅。各車とも **上 = 追従視点** (車が見える)、**下 = カメラ映像** (センサカメラと同じ取付・ピッチ・画角を画面解像度で描く。自車は写さない) | `sim.yaml` のカメラ諸元 |
| 左上 / 右上 | P1 / P2 パネル: `Auto`・`Drive` バッジ、順位 (1st/2nd)、km/h、`Lap 1/3 / 11.25s  Sec 6` | 下記 |
| 上中央 | 円形ミニマップ (`TOP` = 北が上の固定)。走行レーンの帯・壁 (白/赤、⑤仕切りも)・スタートライン・車 (色つきの丸 + 進行方向の矢じり)。✎ 2026-09-29: 中心線・参照線は描かない (コースが分岐し追い抜きもあるので 1 本の線は実際の走りと合わない) | `course.json` の `walls` と `centerline_*` |
| 右上隅 | FPS | |
| スタート | `Waiting for start flag...` → 5,4,3,2,1 → `GO` | `/sim/countdown` (`race_start.py` が `/run` の前に 1 秒おきに送り、`/run` と同時に 0)。スタートは 5 秒遅くなる。`race_start.py --no-countdown` で省ける |
| ゴール | 全車が `-laps` 周 (既定 3 = 予選) を終えたら WINNER の結果表: 順位・車名・FIN・合計タイム、各周のラップタイムとベスト | 下記 |

- **周回・ゴール判定**は lap_counter の `/lap_count` に合わせる (黄のぶんは `race_relay.py --msg int32` で
  `/lap_count@82` → `/sim/rival_lap_count@81`)。来ていなければ中心線上の進捗から Unity 側で数える。
- **ラップタイム・合計タイム**は sim 時間。vehicle_sim はレース開始 (`/odom/reset`) で sim 時間を 0 に戻すので、
  そこを起点にする。race_manager の公式値との差は約 0.13 s (計時の起点の差)。
  ★手動復帰の +5 s/回は Unity に来ないので結果表には入らない。公式の成績は `race2.sh` の出力 / `race_manager` のログ。
- **セクタ**は 1 周を進捗で 8 等分 (Sec 1〜8)。**順位**は同じ位置から数えた道のり (P2 はスタートの前後差を足す)。
- 中心線は `export_unity_course.py` が `course.py` から `course.json` に書き出す (`centerline_shortcut` / `centerline_long`。
  外周経路なら `-route long`)。
- **表示の滑らかさ**: 状態は 50 Hz・到着は不揃いなので、そのまま置くと 100 fps 超の画面でカクつく。
  表示用の車体姿勢は、状態の stamp を時間軸にして最新の状態から速度とヨーレートで「今」まで補外する
  (`SimBridge.PoseSmoother`、最大 60 ms)。配信するセンサカメラは補外しない (画像の stamp = その姿勢の stamp)。
- 起動引数: `-laps N` (0 で結果画面なし) / `-aicview both|chase|camera` / `-route shortcut|long`。
- AI チャレンジにある `Boost` バッジと速度横の赤字の秒数は、対応する機能が無いので出していない。

## 画面の見方 (`-layout rviz` = RViz と同じ表示)

| 位置 | 内容 | 定義元 |
|---|---|---|
| 左 | 車載カメラ画像。2 台レースでは上 = 青 (`/camera/image_raw` として配信)、下 = 黄 (表示専用) | `sim.yaml` のカメラ諸元 |
| 右 | 真上からのコース全景 (右 = +x、上 = +y、暗い背景) | `course.py` |
| 右 | 速度色の走行軌跡 (青→緑→赤、2.5 m/s で赤、0.03 m ごと・最大 700 点) と凡例バー (x = −0.75 m) | `sim.yaml` の `sim_viz` |
| 右 | 占有格子: 青 = 赤紫 / 薄い水色、黄 = 黄 / 薄い黄 | `/fusion/local_map` |
| 右上 | 2 台の走行距離・速度・先頭と差 | `/sim/render_state` の `distance` |

全景ではトンネルの骨組み・ライト架台・会場の床を描かない (床・軌跡・格子を隠さないため)。
表示の文字は英数字 (Linux の Unity 標準フォントに日本語グリフが無い)。

## 2 台レース (青 vs 黄)

```bash
./unity/race2.sh         # 既定 3 周 = 予選と同じ (3 周の合計タイム)。./unity/race2.sh 10 で周回数を変える
```

- **予選の条件**: 3 周の合計タイム、⑤狭い道の中央仕切り**あり** (`narrow_divider:=true`。△3 p.30-31
  「試走会/予選/決勝ラウンドすべてで設置予定」)、⑥矢印は進行方向のみ。

- 青 = MPPI (ROS_DOMAIN_ID 81、Unity のカメラ画像を使う)、黄 = Pure Pursuit (ドメイン 82、カメラなし)。
  それぞれ vehicle_sim + 車両スタック一式を別ドメインで動かし、`race_relay.py` が黄の姿勢を
  青のドメインへ `/sim/rival_state` として転送する。
- スタートは**規約のスタートライン**から (2026-09-27〜): 黄がライン 3、青がライン 2 (1.80 m 差、車の前端をそろえる)。
  スタートラインは p.21 の図の位置 (2.56 / 4.36 / 6.16 m。p.24 の寸法の数値 250/180/180 cm は図と食い違うので、
  スタート 2 = P2/P3 の境の柱のすぐ右を採った)。入れ替えは `BLUE_AHEAD_M=3.847 YELLOW_AHEAD_M=2.047`
  (起動引数 `start_offset_m` = 中心線の弧長)。周回は各車が自分のスタートから累積ヨーと距離で数えるので、タイム比較は公平。
  横並び (`start_lateral_m`) はすぐ同じ走行線に合流して重なるのでやめた。
- ゴール後は 2 台とも周回判定の位置付近で止まるので、そこでは重なることがある。
- スタート合図は `race_start.py` が両ドメインへ同時に送る (別々の `ros2 topic pub` だと到着が 2.7 秒ずれた)。
- **sim だけの特別なデータは車両に渡さない** (2026-09-28): 実機の車両は自車位置・相手を LiDAR・オドメトリ・カメラから
  推定するので、sim も真値 (位置・速度・相手の情報) を車両スタックの入力に出さない。真値は採点・表示用の `/sim/*`
  (`/sim/render_state`、`/sim/odom_truth` など) だけに出し、PC の道具 (ゴースト・採点・表示) はそちらを読む。
- **相手は実体** (2026-09-27〜。`race_physics:=true` = `vehicle_sim_race.py`。元の `vehicle_sim.py` は変えていない):
  - 車どうしの衝突: 車体に収まる 4 円 (後軸から 0 / 0.07 / 0.14 / 0.21 m、半径 0.095) の剛体衝突。2 台は同じ質量として
    各 sim が半分ずつ受け持つ。相手の姿勢は中継の遅れ (stamp との差) とヨーレートで先へ進めて判定する
    (補わないと、後ろの車だけが接触を検知する)。衝撃は IMU の加速度に出る。
  - 相手を LiDAR・超音波 (HC-SR04 ±15°)・ToF (VL53L0X ±12.5°) に写す: 壁より手前にあり、ビーム高さが車体
    (0.015〜0.13 m) に入るとき。LiDAR は視野 270° (後方 90° は死角)。
  - `/opponent_info` は **既定では sim から出さない** (2026-09-28)。実機では Jetson の検出ノードが `/scan` から作るので、
    sim が出すと sim だけの近道になる。環境変数 `RIVAL_OPPONENT_INFO=1` のときだけ、LiDAR の検出から作る
    (相手に当たった光線 3 本以上で detected、3 スキャンで stable。距離は表面まで、接近速度は距離の変化率、
    自車速は `/odom` (車両側の推定) から。真値の位置・速度は使わない)。
  - `race_relay.py` は黄→青だけでなく青→黄にも姿勢を送る。2 台の位置と距離は `~/.ros/log/race2_pose_81.csv` / `_82.csv` (10 Hz)。
- **青を Jetson で**: `BLUE_HOST=jetson ./unity/race2.sh` で、PC は青の sim_host (ドメイン 81) と黄の一式だけを立てる。
  Jetson で `ROS_DOMAIN_ID=81` の `vehicle_stack.launch.py use_camera:=true use_mppi:=true` を起動すると、
  それを検出してスタートする。DDS は有線に向けておく (この PC は cyclonedds の有線設定、Jetson は `sim_link_env.sh` で確認)。
- **ゴースト** (`./unity/race_ghost.sh`): 記録した相手の走り (`race2_pose_<ドメイン>.csv` の自車列) を
  `/sim/rival_state` として再生する (`ghost_replay.py`)。相手の走行スタックを動かさず、毎回同じ相手で比べられる。
  既定は `unity/ghosts/yellow_mppi_safe_line3_solo.csv` (MPPI・safe・カメラなし・単独・ライン 3 から 41.99 s。✎ 2026-09-28 に新しい坂道で取り直した ── `unity/ghosts/README.md`)。青が動き出した瞬間に再生を始める
  (動き出しは sim の `/sim/render_state` の速度で判定する。`/odom` は車両側の推定なので読まない)。
  - `GHOST_RATE=1.2` で記録より速く再生する (後ろから追いついて押す場面を作る。押された後の復帰の試験。2026-09-28)。
  - CSV の 1 行目が `#hidden` なら相手を出さない (1 台で走らせるとき。コースの外に置くと Unity のミニマップが
    相手の点を画面の決まった位置に描き、自車と一緒に動いて見える)。
  - ✎ 2026-09-28 に②坂道の位置を直したので、ゴーストを取り直した (古い記録は仕切りを突き抜ける)。黄 PP は新しい坂道の S 字を
    曲がり切れず取り直せなかったので、MPPI・safe の単独で記録してある (`unity/ghosts/README.md`)。
- **スピン注入** (検証用・`vehicle_sim`): `MINICAR_SPIN_AT_XY="x,y,t_min,角度rad,秒"` で、sim 時刻 t_min 以降に (x,y) の
  0.3 m 以内へ入ったとき車体を回す (ヨーレートに足すのでジャイロにも出る)。他車に回された場面・壁に突っ込む場面を 1 台で作る。
  例: `4.5,1.2,0,1.5708,0.3` = 下の直線で左へ 90° (北の壁に突っ込む)、`4.5,1.2,15,3.1416,0.6` = 180° (逆向き)。
- 黄の既定の profile は safe (`YELLOW_PROFILE`)。attack は MPPI 用の速度上限 (use_route_speed_cap) が PP に効かず、
  コーナーに速いまま入って壁に当たった (2026-09-27: safe 3 本は壁接触 0、attack 5 本は 1〜6 回)。
- 車載カメラ: 左パネルに青 (上・配信する `/camera/image_raw`) と黄 (下・表示専用) を並べる。
  **カメラには相手の車を写す** (前の車が見える)。★青の画像は青の制御スタックに入るので、
  「カメラには車が見えるが LiDAR には居ない」食い違いになる。センサ入力を揃えたいときは
  `UNITY_ARGS="-camghost" ./unity/race2.sh`。
- Unity: 既定は AI チャレンジ風の表示 (カウントダウン → 走行 → WINNER の結果表)。**L キー**で RViz 表示・追従視点へ。
- ログ: `~/.ros/log/race2_{blue,yellow,relay,unity}.log`
- 終了: Ctrl-C (または `kill -TERM`)。Unity を TERM で閉じてから ROS を止めるので、録画中でも mp4 が閉じる。
  ★ バックグラウンドで起動した場合、非対話 bash は SIGINT を無視するので `kill -TERM` を使う。
- 結果 (2026-09-18・3 周・⑤仕切りあり・1 本・ばらつき未評価): 黄 41.92 / 青 42.77 s、両者 手動復帰 0。
  ラップは 黄 13.80 / 14.16 / 13.82、青 14.66 / 14.00 / 14.03 s (差のほとんどは 1 周目)。
- 以前の結果 (**⑤仕切りなし**の条件。各 10 周・1 本ずつ・ばらつき未評価): 青 138.06 / 黄 146.99 s (黄が lane_follow 中にスタック→+5s)、
  同期スタート後は 黄 134.64 / 青 138.77 s (両者 手動復帰 0)。
  5 周 × 4 本 (表示を変えながら録画): 黄 67.26〜67.81 / 青 68.41〜69.16 s、全て手動復帰 0。
  差のほとんどは 1 周目 (青が約 1 秒遅い)、2 周目以降のペースはほぼ同じ。
- 相手の占有格子は `race_relay.py --msg grid` で `/fusion/local_map@82` → `/sim/rival_local_map@81` に転送する
  (race2.sh が起動。ログ `race2_relay_grid.log`)。

## 3 台レース (決勝、✎ 2026-09-28)

```bash
./unity/race3.sh                                   # 決勝 (3 分 + 駐車 1 分)・矢印は周回ごとに左右を入れ替え
RECORD=~/Videos/final3.mp4 ./unity/race3.sh        # 録画 (カウントダウンから)
MODE=qualify LAPS=3 ./unity/race3.sh               # 予選の 3 周
BAG=/tmp/final3_bag ./unity/race3.sh               # 青の自己位置を rosbag に (真値は race3_pose_81.csv)
FINAL_S=30 ./unity/race3.sh                        # 決勝を 30 s にして駐車のフェーズを早く試す (3 台が近いまま駐車に入る)
```

- 青 (81): MPPI・カメラあり (矢印を読む)、黄 (82)・緑 (83): Pure Pursuit の相手役 (`YELLOW_MPPI=true` で MPPI)・カメラなし。
  MPPI 2 台 (青・黄) + PP 1 台 (緑): `YELLOW_MPPI=true YELLOW_PROFILE=attack BLUE_PROFILE=attack ./unity/race3.sh`
  (2026-09-29: attack 11 周・11 周、safe 10 周・10 周で自動復帰 0・0、4 本とも 2 台とも駐車成功)
  スタートはライン 1/2/3、駐車枠は P1/P2/P3。黄・緑は矢印を sim から受け取る (`arrow_sign_from_sim`、看板に向かう間だけ)
- 信号は 1 つ: 青の sim が周回ごとに左右をランダムに決め (`arrow_dir:=random`、規約 p.30。`ARROW=alternate` で必ず入れ替え)、黄・緑の sim は中継の `/sim/arrow_master` に従う
  (`arrow_follow`)。3 つの sim が別々に切り替えていた
- 車どうしの衝突と LiDAR・超音波・ToF への映り込みは、各車の sim が他の 2 台 (`/sim/rival_state`・`/sim/rival2_state`) で判定
- Unity の画面は自動運転 AI チャレンジの 3 台の構成: 上段 左 P2 / 右 P3、下段 P1 (横幅いっぱい)、どれも追従視点。
  パネルは P2 左上・P3 右上・P1 左下、ミニマップは画面の中央。決勝では `-laps 0` (3 周の結果表を出さない)
- 起動待ちは各車のログで判定する (以前は ros2 topic で順に問い合わせていて 183 s → 11 s)
- PC 1 台の負荷: 最適化 (architecture.md「CPU」) の後でロードアベレージ 17・Unity 60 FPS (`-fps`、既定 60)・録画 30 fps
- 検証用の仕掛け: `MINICAR_YAW_KICK_AT_XY="x,y,t_min,角度deg"` (向きだけを一瞬で回し、ジャイロには出さない = 推定の向きの
  大きなずれを作る)。止まった車は位置を 2 行だけ書いたゴーストの CSV で置ける。`MINICAR_POS_KICK_AT_XY="x,y,t_min,dx,dy"` (位置だけを地図の向きで
  ずらし、車輪・IMU には出さない = 他の車に押されて自己位置がずれた状態を作る。✎ 2026-09-30)
- 距離センサの構成の検証 (✎ 2026-10-07): `BLUE_RANGE` / `YELLOW_RANGE` (all|none|no_tof|no_sonar|rear_sonar_only|rear_only) で
  超音波・ToF を出さない (実機で外した・`ranges_off` で使わないのと同じ)。`REAR_DIAG_TOF=true` で後ろの左右の斜めの ToF (±35°、
  回帰の `race_ghost.sh` にも通る。向きは起動引数 `rear_diag_angle_deg`)。`FLAKY=sonar_rear DROP_P=0.2 GHOST_P=0.05` で
  青と黄のそのセンサを不安定に (1 回ごとに 20% 出さない・5% で 0.03〜0.40 m の近い値)。回帰は `BLUE_RANGE=... ./unity/regress.sh`。
  結果は docs/final3_logic_tree.md 26.・27.
- 実機の前の悪条件 (✎ 2026-10-07): `CAR_SIM_ARGS` で青と黄の sim に引数を足す (+ で区切る)。`lidar_black_area:=7.5,0.56,10.2,3.25`
  (トンネルの黒シート: 範囲の壁に当たった LiDAR の光線が返らない。`lidar_black_p:=0.5` で半分、`tof_black:=true` で ToF も)、
  `wheel_speed_scale:=0.9` (車輪速の縮尺の誤り)、`lidar_mount_yaw_rad:=0.0175`・`lidar_mount_x_m:=0.03` (実際の LiDAR の取付。
  sensor_fusion の値と違えると取付の測り違いになる)、`rear_diag_angle_deg:=45.0` (後ろの斜めの ToF の向き)。
  回帰も `CAR_SIM_ARGS=... ./unity/regress.sh`。`BLUE_RANGE=no_front_sonar` で前の超音波だけ外す。結果は 28.
- 実機の ESC・RPM センサの癖 (✎ 2026-10-09、10/7 の実走 `tools/fwd_lidar.py` より): `throttle_deadband_rev:=0.22` (後退はスロットル
  0.22 未満で動かない。超えたぶんを 0〜1 に伸ばし直す)、`throttle_deadband_fwd:=0.10`、`wheel_pulse_coast:=true` (惰行中 |スロットル| < 0.05 は
  車輪のパルスが出ない)。3 台戦 20 本で 17.69・駐車 40/40 (結果は 30.)

## 回帰の固定の場面 (✎ 2026-09-29)

```bash
./unity/regress.sh                     # attack と safe で全部の場面 (1 本 1〜2 分、計 20 分ほど)
./unity/regress.sh attack slow nb      # 場面を選ぶ
```

PC だけで青 (MPPI・カメラなし) を 3 周の予選で走らせ、相手はゴースト。結果は `~/.ros/log/regress/<日時>/summary.txt`
(`unity/regress_sum.py`: タイム・自動復帰・接触・後ろにつく/回り込み/入り直しの回数・真値の周回との一致・逆走・停止時間)。
単独 (`solo`) との差が、1 回のやり取りあたりの損失。

| 場面 | 相手 | 見るもの | 2026-09-29 (attack / safe) |
|---|---|---|---|
| `solo` | なし | 基準 | 35.54 / 42.12 s |
| `slow` | ゴースト B を 0.5 倍 (遅い先行車) | 後ろで止まらず抜けるか | 39.18 / 41.41 s (対策前 51.25 / 58.02) |
| `static` | トンネルの出口 (7.69, 3.51) に止まった車 (②坂道の出口の東の端から 23cm 東) | 横を速さを保って通れるか | 損失なし (✎ 2026-12-28: ②坂道の切れ目を 6.41〜7.46 に直したので、場面の車も 7.28 → 7.69 に動かした。動かす前は坂道の出口をふさいで完走できなかった) |
| `gB` / `gB12` | ゴースト B (1.0 / 1.2 倍) | 同じ速さ・後ろから追われる | 36.02 / 42.57、38.64 / 43.71 s |
| `nb` | ⑤の北の車線を止まった車がふさぐ | 下がって南へ入り直すか | 72.25 / 76.31 s (入り直し 3 回) |
| `sn` / `sl` | 前を走る車が 2 周目に⑤の入口 (6.68, 5.64) / L1 の途中で急に止まる | 追突しないか・入口をふさがれても抜けられるか | `sn` 41.39 / 46.42 s (9/30 まで★完走できなかった) |

場面のゴーストは `unity/scenarios/` (止まった車は同じ位置の 2 行だけの CSV)。DDS はループバックだけの
`unity/scenarios/cyclonedds-local.xml` (既定)。

## sim の物理・センサの直し (2026-09-28、真値なし検証で発見)

sim から真値を外してスタックを車載センサの推定だけで走らせる検証 (ブランチ `wip/no-truth`) を、PC の 1 台構成
(`sim.launch.py use_lidar:=true profile:=attack`、sim が実時間から遅れない環境) で回して見つけたもの。

- **制動中の摩擦円** (`vehicle_sim.py` の `_integrate_motion`): 横方向を優先していたので、旋回で横の要求が限界を超えると
  `util_y=1` → 前後に使える上限 `a_x_cap = a_x_pure·√(1−util_y²) = 0` になり、**ブレーキ指令を出しても全く減速しなかった**。
  決勝モードで速度 2.98 m/s のまま 1.4 s 惰性で走り、坂道ヘアピン出口 (7.26, 2.28) の壁に正面衝突した
  (Jetson 側の (7.48, 2.29) の衝突も同じ型)。実車は滑っているタイヤの摩擦が滑る向きに働くので、ブレーキで減速し、そのぶん曲がらなくなる。
  → 制動要求 (`a_cmd < 0`) で前後＋横が摩擦円を超えるときは、両方を同じ比で縮める (楕円の飽和)。加速側は従来どおり。JetRacer sim にも同じ修正。
- **制動中の車輪速** (`brake_slip_underspeed`): 従来は制動中も車輪が速く回る扱いで、滑り率の上限 0.9 に張り付くと車輪速が真の速度の 10 倍
  (29.8 m/s) になっていた。既定を true (物理どおり車輪が遅くなる) にした (9/26 の sub8 で見つかっていた sim の忠実度の直し)。
- **カメラの対地速度** (`lane_detector` の位相相関): PC の既定のカメラ描画 (opencv) は床に模様が無く (帯の輝度の標準偏差 2.8、実機のカーペットは 7〜15)、
  1.4〜1.8 m/s でも −0.03〜0.1 m/s を返していた。融合がこれを採用して融合速度 0.1 m/s・滑り率 0.99 になり、トンネル手前で止まった。
  → 床の模様が弱い (標準偏差 < `gs_min_texture` 4.0)・相関が弱い・シフトが帯の 1/3 を超えるフレームでは出さない。
  なお方針 (ユーザー、9/28) として、カメラの対地速度はモードに依らず走行に使わない (トンネルがあるため)。予選はカメラをデバッグ録画だけに使う。

PC 1 台構成の結果 (attack・3 周・真値なし):

| 条件 | 本数 | 結果 |
|---|---|---|
| カメラなし (6dae825 + 上の物理の修正) | 5 | 5/5 完走・34.87〜35.44 s (真値ありは 33.9)・壁接触 0・自動復帰 0。融合の位置誤差 p95 0.20〜0.27 m、速度誤差 p95 0.14〜0.18 m/s |
| 予選 + カメラ (デバッグ用のみ、`mode:=qualify`) | 3 | 3/3 完走・34.77〜39.12 s・壁接触 0 |
| 決勝 + カメラ (物理の修正前) | 2 | 1 本は 10 周安定、1 本は上の制動の不具合でヘアピン出口に衝突 |
| 決勝 + カメラ (物理の修正後) | 2 | 2 本とも 10 周 (130 s で打ち切り)・壁接触 0。ラップ 1 周目 13.8、以降 11.3〜11.8 s |
| 真値あり (`truth_topics:=true`)・物理の修正後 | 3 | 34.59 / 34.72 / 34.78 s・壁接触 0 |
| 真値あり・物理の修正前 (比較) | 2 | 1 本 34.80 s、**1 本は同じヘアピン出口 (7.42, 2.28) に衝突** (真値の有無に依らない不具合だった) |

- 物理の直接の試験 (VehicleSim の `_integrate_motion` を dt 0.01 で回す、μ 0.85): 直線の全制動 6.51 m/s² (修正前と同じ・荷重移動込みの理論 約 6.6)。
  限界旋回中の制動は修正前 a_x 0.00・v 2.90 のまま → 修正後 a_x −4.7〜−5.9、合成の最大 7.35 m/s² (μg 8.34 以下)。
- 真値ありの PC の値 (34.6〜34.8 s) が Jetson の基準 33.9 s より遅いのは PC と Jetson の環境の差 (修正前の sim でも PC では 34.80 s)。
- この PC は `PYTHONNOUSERSITE=1` が無いとユーザー site の numpy 2 を拾い、sensor_fusion・local_planner・mppi が起動しない (race2.sh は設定済み)。

## 録画 (軽い・カクつかない)

デスクトップを `x11grab` で撮ると、Wayland (Unity は XWayland) で黒画面やカクつきが出る。
Unity が描いた画面をそのまま ffmpeg (libx264 ultrafast) へ流して録画する。

```bash
sudo apt install -y ffmpeg                          # 初回のみ
RECORD=~/Videos/race.mp4 ./unity/race2.sh           # 2 台レースを録画 (カウントダウンから)
RECORD=~/Videos/race.mp4 RECORD_FROM=start ./unity/race2.sh   # 起動直後から録る
# 単体: MinicarSim.x86_64 ... -record ~/Videos/run.mp4 -recordfps 30 -recordwidth 1280
```

- `race2.sh` の録画は**スタートのカウントダウンから**始まる (`-recordfrom countdown`。起動待ちの 30 秒ほどを録らない)。
  単体の既定は起動直後から (`-recordfrom start`)。
- 画面 (追従視点 + HUD + センサ画像) を実時間どおりに記録する。描画が遅れた区間は直前のフレームを複製。
- 断片化 mp4 なので、途中で止めてもそこまでは再生できる。
- 1 周だけ切り出すとき: 周回の時刻は `~/.ros/log/race2_blue.log` の `LAP n 完了` (壁時計)。
  動画の 0 秒 = 録画開始 ≒ (mp4 の更新時刻 − フレーム数/fps)。例:
  `ffmpeg -ss 64.52 -i race.mp4 -t 13.81 -c:v libx264 -crf 20 lap5.mp4` (誤差 1 秒未満)
- 見た目の確認用に `-shotdir <dir> -shotinterval <秒>` で画面を PNG 保存できる。
- 画面は GPU 上で幅 1280 (`RECORD_WIDTH`) に縮めてから取り出す。フル解像度 (1850x1016) だと
  センサ画像の配信が 30→21 Hz に落ちた。1280 幅では 29.4 Hz、走行中の動画は実効 26〜29 fps。

## 3 つの版 (Built-in・URP・HDRP) と会場・車体 (✎ 2026-10-05・10-06)

jetracer_sim (同じ PC の ~/jetracer/jetracer_sim) と同じ仕様。**3 版の絵の仕様は HDRP を正として同じで、違いはパソコンへの負荷だけ**
(水野 2026-10-06)。絵の数値は `RenderCompat` にまとめてあり、色空間は 3 版とも Linear。

| 版 | 会場 | 使いどころ | 重さ (部屋・medium、jetracer_sim の計測) |
|---|---|---|---|
| Built-in (`unity/build_player.sh`、`unity/MinicarSim/Build`) | **コースそのもの + 地面と空だけ** (部屋の壁・窓・椅子などは描かない。コースの走路・壁板・区域・矢印板・暗幕・ミラーボールは同じ) | **検証の既定** (regress.sh・race2.sh・race3.sh)。走りの論理・3 台戦の得点 | 192 fps |
| URP (`unity/migrate_urp.sh`、`unity/MinicarSimURP/Build`) | 実際にコースを組んだ部屋 (`CourseBuilder.Room.cs`) | カメラが効く確認 (矢印の検出を部屋の背景で) | 227 fps |
| HDRP (`unity/migrate_hdrp.sh`、`unity/MinicarSimHDRP/Build`) | 部屋 | 見た目の基準・録画 | 114 fps (プレイヤーだけで CPU 250〜290 %) |

- `-venue` は無い (従来の会場 plain・カプセルの観戦者・背景の幕は無くした、水野 2026-10-06)
- 画質 `-quality low|medium|high|auto` は 3 版とも同じに当たる (`RenderQuality`)。配信するセンサ画像は段階によらず同じ
- 車体 `-owncar` / `-rivalcar` / `-rival2car`: `b787` | `nd` | `rx7` | `ae86` (787B・ロードスター ND・RX-7・ハチロク。TT-02 の寸法の 1/10 相当、`CarModel.Shell.cs`)。
  見た目だけで物理は変わらない。省略で従来の車体。ミニカーの会場では車の屋根のセンサマストを付けない
- 版を変えるとセンサ画像の背景が変わる (Built-in = 空と地平線、URP・HDRP = 部屋)。矢印の検出は 3 版で確かめた (下の結果)

```bash
./unity/migrate_urp.sh                  # URP 版 (初回 約 10 分)
./unity/migrate_hdrp.sh                 # HDRP 版。初回: 同期 → ① HDRP パッケージ → ② 設定 → ③ ビルド (約 10 分、nice 15)
STEPS="3" ./unity/migrate_hdrp.sh       # スクリプトだけ変えたあと (約 9 分)。sync をやり直したら 1・2 も
DRI_PRIME=1 PLAYER=$PWD/unity/MinicarSimHDRP/Build/MinicarSim.x86_64 \
  UNITY_ARGS="-quality high -owncar rx7 -rivalcar nd -rival2car b787" RECORD=out.mp4 ./unity/race3.sh
```

- ⚠️ 車体を変えると、配信するセンサ画像 (矢印の検出) に写る相手の形も変わる。**検証では車体の引数を付けない**
- 矢印の検出 (2026-10-06): 部屋では赤い壁を標識と取り違え、Built-in の空では地平線の明るい帯に標識が飲み込まれていたのを直した
  (色で候補を選ぶ・標識の色の画素だけのマスクからも候補・min_width_px 14・max_fill_ratio 0.95)。3 台戦で、看板に向かう間の票は
  Built-in 15.3・URP の部屋 14〜15 票/回 (0 票の回なし)、得点 Built-in 20 本 17.86 ±0.22・URP 10 本 17.43 ±0.39
- HDRP 版のプレイヤーは CPU を 250〜290 % 使う (この PC で部屋の会場の 3 台戦 1280×720 high が 37〜60 FPS)。検証の計測と同時に動かさない。
  ノート PC は `DRI_PRIME=1` で単体 GPU を使う (無いと内蔵 GPU で遅い)
- 録画は描画 API で上下の反転を切り替える (HDRP 版 = Vulkan は返さない、`ScreenRecorder.cs`)
- sync の直後の段 2 の 1 回目は Unity が HDRP の取り込み中に落ちることがある (fatal signal 5・crn の semaphore。2 回とも 2 回目で通った) → migrate_hdrp.sh が 1 回だけやり直す
- URP 版の段 2 (UrpSetup) は、材質の変形 (Resources/URPVariants・Mat_URPCoat) を設定値とテクスチャも入れて保存する。UrpSetup.cs を直したら段 2 からやり直す
- 車体の改定 (jetracer_sim 8188133): ロードスターを ND らしい断面・塗り分け・黒 8 本スポークに、RX-7 を 4 面図どおりの前後位置・窓まわりに
- 同じ PC で jetracer_sim の sim も動く。ROS のポートはこちら 10000・向こう 10001、ドメインはこちら 0・81〜83・向こう 42〜44 で分かれている。
  片付けは `jetson/ros_ws/tools/own_stack_pids.sh` でこのワークスペースのプロセスだけに絞る
