# 10/10 試走会① rosbag 記録の手順

試走会の日は **データを取るだけ** にして、解析は持ち帰ってから行う (設計記録 S2)。
この手順書は、そのためのデータを取りこぼさないためのもの。走行メニュー (⓪〜⑧) は
設計記録の「10/10(土) 試走会① 測定メニュー」に従う。

## 何のために録るか

| 持ち帰って確かめること | 使うトピック |
|---|---|
| **実機の自己位置のずれ** (sim の誤差 中央値 1 cm は楽観的。9/12 の試走では S 字・トンネル・坂道まわりで軌跡が仕切りを越えた) | `/scan`・`/imu/data_raw`・`/odom`・`/fusion/odom`・`/fusion/state`・`/tf_static` と、下の「自己位置の参照データ」 |
| 自己位置に頼る機能の実機での振る舞い (再位置決め・周回の数え方・仮想の壁・切り返し・脱出) | `/route/status`・`/lap_count`・`/behavior/*`・`/active_controller` |
| 較正 ②舵の実現率と時定数・③タイヤ径・④μ | `/actuator_cmd`・`/drive_cmd`・`/imu/data_raw`・`/sensors/wheel_distance` |
| 走行の指標 (cte p95・壁余裕・救済) | `tools/bag_eval.py` が読む `/route/status`・`/fusion/local_map`・`/behavior/stuck` |
| MPPI の健全性 (⑧) | `/mppi/diag`・`/mppi/healthy` |

生のセンサ (`/scan`・IMU・車輪・ToF・超音波) が残っていれば、持ち帰ってから設定を変えて
自己位置を計算し直せる。**生のセンサが欠けた bag は後から取り返せない** ので、下の確認を毎回行う。

## 前日までに (自宅)

1. **Jetson を main の最新にしてビルドする**
   ```bash
   cd ~/minicarbattle2026 && git pull && git log --oneline -1   # 持って行くコミットを紙に書く
   jetson/scripts/build.sh
   ```
2. **空き容量を確かめる**。`df -h ~` で 20 GB 以上あること。1 本の大きさは下の予行演習で測る
   (カメラ JPEG 15 Hz を含むので、1 分で数十〜100 MB 程度と見込む)。古い bag は PC へ移して消す。
3. **予行演習** (机の上・車輪を浮かせて 30 秒)。本番と同じ起動で録り、確認スクリプトを通す。
   ```bash
   ros2 launch minicar_bringup race.launch.py use_mppi:=true v_max:=0.6   # 録画は既定で入る
   # 30 秒待って Ctrl-C (1 回だけ押して、終わるまで待つ)
   python3 ~/minicarbattle2026/jetson/ros_ws/tools/bag_check.py ~/bags/$(ls -t ~/bags | head -1)
   ```
   `N/N 本 OK` になること。★ が出たトピックは、そのノードかセンサが動いていない。当日までに直す。
   `du -sh ~/bags/<その bag>` を 30 で割れば 1 秒あたりの大きさ。
4. **印刷して持って行く**: この手順書・走行記録表 (下)・測定メニュー。

## 当日: 走る前の点検と較正 (✎ 10/8、この順で。詳しくは docs/calibration.md)

1. **起動前**: `./jetson/scripts/check_hw.sh` (依存・シリアル・I2C・カメラ・LiDAR の到達・MAXN)
2. **起動後・静止**: `ros2 launch minicar_bringup calibration.launch.py` を上げて `./jetson/scripts/check_live.sh`
   (★NG があれば直してから先へ。IMU の重力・ジャイロ、地磁気の大きさ・伏角、LiDAR の写り込み、ToF・超音波の途切れと誤検出)
3. **地磁気の回る向き (最初に必ず)**: `./jetson/scripts/check_live.sh --mag-turn` (手で左へ 90° ほど回す)。
   ★NG (地磁気がジャイロと逆に回る) なら mpu9250_node の `mag_axis_remap` を切り替える (既定 `ak8963` ↔ `none`)。
   直るまでは fusion.yaml の `use_magnetometer: false` で走る
4. **モーターの電流で地磁気が乱れないか** (車輪を浮かせる): `check_live.sh --motor-test`。乱れが 15° を超えるなら
   地磁気を ESC・モーターから離すか、`use_magnetometer: false`
5. **較正** (`./jetson/scripts/calibrate.sh` のメニューの順): 地磁気 fit (水平に 2 周) → IMU → ステア PWM → スロットル →
   LiDAR の取付 (板に平行に置く) → 車輪速の縮尺 (5 m のメジャー or 前の壁) → 地磁気 heading (コースの 0/90/180/270° に置く) →
   ToF・超音波 (0.2/0.5/1.0 m の板)。書き換えは `--write` のときだけ (元は .bak に残る)
6. **アクチュエータ** (車輪を浮かせる): `check_live.sh --actuators` (ステア左右・スロットルの向きを目で見て y/n)
7. **車輪速の換算は 10/7 の実走で合わせ済み** (0.0310 m/パルス、hw_params.yaml)。較正し直す必要はなく、`calibrate.sh` の車輪速 (lidar) で
   確認だけ。**後退の動き出しのスロットル** (10/7 は 0.22、前進は 0.10 の想定) を `calibrate.sh` のスロットルで測り、駐車の後退の
   出だしが遅ければ control.yaml の `min_throttle_to_move` を見直す (sim ではそのままで駐車 40/40)

sim での事前の確かめ (10/7〜10/8、docs/final3_logic_tree.md 27.・28.): 車輪速の縮尺 0.8〜1.1 倍・LiDAR の向き 1〜3°・取付 3 cm の
ずれでも予選 3 周は走れる (少し遅くなる)。トンネルの壁が LiDAR に見えなくても (黒シート) 予選は走れるが、3 台戦で
トンネルの中で接触すると自己位置を取り戻せず出られない回があった (40 台中 1)。**① 黒シートの反射の測定では、LiDAR・ToF と
一緒に前の超音波の値も記録する** (ToF・前の超音波を外すかの判断に使う)。不安定な距離センサは hw_params.yaml の
`ranges_off` で外せる (前の超音波・ToF は外しても sim の得点は変わらない。**後ろの超音波は残す**)

## 当日: 毎回の走行 (⑤⑤b⑥⑦⑧⑧b)

録画は `race.launch.py` の既定 (`record:=true`) で入る。bag は `~/bags/<日時>_<mode>/` にできる。

1. 起動する。**起動ログの「録画先: ~/bags/…」を走行記録表に写す** (後で bag と走行を結びつける唯一の手がかり)。
   ```bash
   ros2 launch minicar_bringup race.launch.py use_mppi:=false            # ⑤ の例
   ```
2. 車をスタート位置に置き、`jetson/scripts/start.sh` でスタート。
3. 走り終えたら `jetson/scripts/stop.sh`。**そのあと 3 秒待ってから** launch の端末で **Ctrl-C を 1 回**。
   `rosbag_record` が終わるまで待つ (Ctrl-C を連打しない・電源を先に切らない。途中で切ると
   metadata.yaml が書かれない)。
4. 確認する (10 秒で終わる)。
   ```bash
   python3 ~/minicarbattle2026/jetson/ros_ws/tools/bag_check.py ~/bags/$(ls -t ~/bags | head -1)
   ```
   ★ が出たら **その場で原因を見て撮り直す** (持ち帰ってからでは取り返せない)。
   `metadata.yaml が無い` と出たら `ros2 bag reindex <bag> -s sqlite3` で作り直してから再確認。
5. 走行記録表に 1 行書く。

### 走行記録表 (1 本 1 行)

| 時刻 | 録画先 (bag の名前) | メニュー | 起動引数 | 周回 | 救済・接触 (場所) | 気づいたこと (どこで何が起きたか) | bag_check |
|---|---|---|---|---|---|---|---|
| 10:15 | 20261010_101500_qualify | ⑤-1 | use_mppi:=false | 3 | 0 | ― | OK |

「どこで」は、コースの図に印を付けるか、ギミックの番号 (①トンネル・②坂道 …) で書く。
bag を見るとき、この一言があるかないかで探す時間が大きく変わる。

## 当日: 自己位置の参照データ (新規・計 20 分)

実機には sim のような真値が無いので、**位置が分かっている所で自己位置を読む** データを録る。
走行メニューの予備枠 (20 分) か、⓪ の順番待ちの間に行う。どちらも車は起動したまま (スタートしない)
なので、自己位置の計算は走っているが駆動はしない。

1. **目印での静止 (10 分)**: コース上に養生テープで目印を 6〜8 か所貼る
   (スタートライン・トンネルの出口・坂道の手前・④滑り板の北東の角・S 字・狭い道の入口 など、
   9/12 に軌跡がずれた所を多めに)。各目印で **近くの壁 2 枚までの距離を巻尺で測り、写真を撮る**
   (座標への換算は持ち帰ってから地図で行う)。
   そのあと車を起動し、コースに沿って **手で押して** 目印を順に回り、各目印で 10 秒止める。
   止めた時刻を走行記録表に書く。
2. **手押し 1 周 (10 分)**: 同じ起動のまま、車線の中央を手で押して 1 周する (車輪を床に着けたまま。
   持ち上げると車輪の積算距離が止まる)。速さの影響を除いた、センサと地図だけの自己位置のずれが分かる。

起動は録画が入る普段の起動でよい (bag は 1 本にまとめてよい):
```bash
ros2 launch minicar_bringup race.launch.py use_mppi:=true v_max:=0.6    # /run は送らない
```

## 当日: 静止の測定 (① 黒シートの反射)

走行しないので、センサだけ動かして必要なトピックだけ録る。距離ごとに 1 本、名前に距離を入れる。
```bash
ros2 launch minicar_bringup race.launch.py record:=false                # /run は送らない
# 別の端末で (距離 0.3 / 0.6 / 1.0 / 1.5 / 2.0 m ごとに)
timeout -s INT 12 ros2 bag record -o ~/bags/20261010_tunnel_1.5m \
  /scan /sensors/tof_left /sensors/tof_right /sensors/tof_fl /sensors/tof_fr /sensors/sonar_front /tf_static
```
`timeout -s INT` で Ctrl-C と同じ止め方になる (metadata.yaml が書かれる)。

⓪ センサ取付位置と②〜④の較正は、それぞれ普段の起動で録画しておけば bag に入る。
**⓪ で実測した取付位置の値 (lidar_mount_x_m など) は紙に書く**。持ち帰って自己位置を計算し直すとき、
その値を使う。

## 持ち帰り (当日の夜)

1. PC へ移す。PC の空きが少ないので、データ用のパーティションに置く。
   ```bash
   D=/media/mizuno/c2d3f0e2-5c9b-4266-9800-60f8ca4590a7/download/bags_20261010
   mkdir -p $D && rsync -av jetson@192.168.0.15:bags/20261010_* $D/
   python3 ~/minicarbattle2026/jetson/ros_ws/tools/bag_check.py "$D/20261010_*"   # PC でも全部 OK になること
   ```
2. 走行記録表と写真 (目印・舵角・巻尺) を同じディレクトリに入れる。
3. 全部そろったのを確かめてから Jetson の bag を消す。

## 持ち帰ってから (解析の入口)

- 走行の指標: `python3 tools/bag_eval.py <bag> --t0 <走り出し> --t1 <止まった所>`
- 自己位置のずれ: 目印で止めた時刻の `/fusion/odom` と、巻尺から出した目印の座標を比べる。
  手押し 1 周は `/fusion/odom` の軌跡を地図に重ね、車線中央からのずれと、地図照合の適合度
  (`/fusion/state`) が落ちた所を見る。
- この結果で、実機の設定 (再位置決め・周回の数え方・仮想の壁・切り返し・外周への乗り換え) を決める
  (architecture.md「実機の自己位置は sim よりずれる」)。

## よくある失敗

| 症状 | 原因と対処 |
|---|---|
| `bag_check` が `metadata.yaml が無い` | 録画中に電源を切った・Ctrl-C を連打した。`ros2 bag reindex <bag> -s sqlite3` |
| `/scan` が ★無い | LiDAR の電源か有線 LAN (192.168.0.10)。`ros2 topic hz /scan` |
| `/imu/data_raw` や `/sensors/*` が ★遅い | Arduino / IMU の接続。`/vehicle_status` も見る |
| `/drive_cmd` が ★遅い (29.5 Hz 未満) | 録画込みで制御周期が足りない (S5 の本判定)。そのまま記録表に書く。設定は変えない |
| bag がどれか分からない | 起動ログの「録画先」を記録表に写し忘れた。`ls -lt ~/bags` の時刻と記録表の時刻で合わせる |
| 容量が足りない | `du -sh ~/bags/*` で大きいものを確かめ、PC へ移してから消す |
