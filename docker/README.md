# Mac (Apple Silicon) で sim を回す

macOS には ROS 2 Humble が無いので、arm64 の Ubuntu 22.04 コンテナに
`jetson/scripts/install_sim_host.sh` と同じ構成を作って sim だけを回す。
実機のセンサ (シリアル・I2C・LiDAR) には触らない。

本番の PC / Jetson は従来どおり `install_sim_host.sh` を使うこと。
このディレクトリは Mac での検証専用。

## 準備

Docker Desktop が動いていること。初回だけ:

```bash
cd docker && docker compose build
```

イメージは約 2.5GB。`ros-humble-desktop` ではなく `rviz2` と個別の依存だけを
入れている (install_sim_host.sh の 2. と同じ中身から、実機用の chrony と
ネットワーク設定を外したもの)。

### ★ メモリ割当の確認

Docker Desktop の割当が **3.8GB** だと、物理 100Hz + LiDAR + RViz2 を
同時に回すと苦しい。Docker Desktop → Settings → Resources で増やすか、
`rviz:=false` で回すこと。Mac の搭載は 8GB なので、増やせる幅は小さい。

## ビルドと起動

```bash
cd docker
docker compose run --rm sim ./jetson/scripts/build.sh      # 初回とソース変更時
docker compose run --rm sim                                 # シェルに入る
```

コンテナのシェルでは `/opt/ros/humble` と `jetson/ros_ws/install` が
source 済み。`PYTHONNOUSERSITE=1` も入っている。

```bash
# 1 周だけ動かす (GUI なし)
ros2 launch minicar_sim sim.launch.py mode:=qualify use_lidar:=true rviz:=false
# 別シェルから (docker compose exec sim bash)
ros2 topic pub --times 6 --rate 2 /run std_msgs/Bool "data: true"
```

起動から `/run` の送信、周回の成立までを一息でやるなら:

```bash
docker compose run --rm sim ./docker/smoke_test.sh 1    # 1 周
```

環境が組めているかの確認用で、走りの良し悪しは見ない。

リポジトリは `/ws` に貼ってある (Mac 側で編集するとそのまま反映される)。
`build/` `install/` `log/` と `~/.ros` は名前付きボリュームに逃がしてあるので、
Mac 側のツリーはビルド成果物で汚れない。

## GUI (RViz2) を出す

コンテナに X サーバは無い。出したいなら Mac 側に XQuartz を入れる:

```bash
brew install --cask xquartz
```

★ pkg インストーラが sudo のパスワードを聞くので、対話できる端末で実行すること
(非対話では `sudo: a terminal is required to read the password` で失敗する)。
インストール後に一度ログアウト/ログインが必要。XQuartz を起動して
「ネットワーク・クライアントからの接続を許可」を有効にしてから:

```bash
xhost + 127.0.0.1
DISPLAY=host.docker.internal:0 docker compose run --rm sim \
  ros2 launch minicar_sim sim.launch.py use_lidar:=true
```

`sim_split.md` にある「RViz2 の Map 表示がシェーダで落ちる」現象は
AMD/Mesa の話なので、ここでは別の出方をしうる。未確認。

## Unity 描画 (`camera_backend:=unity`)

中継 (ROS-TCP-Endpoint 0.7.0 / `main-ros2`) はイメージに焼いてあり
(`/opt/ros2_unity_ws`、シェルで source 済み)、`compose.yaml` は 10000 番を
`127.0.0.1` だけに公開している。

★ **GitHub のタグ `v0.7.0` は ROS1 版**。ROS2 版は `main-ros2` ブランチで、
中身のバージョンは同じ 0.7.0 (どちらも 2022-02-01 の "Release 0.7.0")。

`sim_host.launch.py` の中継は既定で `127.0.0.1` にしか待ち受けないので
(同じ PC の Unity だけを受ける意図)、コンテナ外の Unity から繋ぐときは
`unity_ros_ip:=0.0.0.0` を渡す:

```bash
docker compose run --rm --service-ports sim \
  ros2 launch minicar_sim sim.launch.py \
    use_lidar:=true use_camera:=true camera_backend:=unity \
    unity_ros_ip:=0.0.0.0 unity_player:=none rviz:=false
```

`unity_player:=none` は必須。プレイヤーはコンテナではなく Mac 側で起動する。

### Mac 版プレイヤー

`build_player.sh` は Mac では `Build/MinicarSim.app` (arm64 / x86_64 の両対応) を作る
(`MinicarBuild.cs` が Editor の OS でビルド先を選ぶ。`-minicarTarget linux|mac` で上書き可)。
コースの書き出しは Mac の python に yaml が無いので、このコンテナで行う:

```bash
UNITY="/Applications/Unity/Hub/Editor/6000.3.3f1/Unity.app/Contents/MacOS/Unity" \
  ./unity/build_player.sh
```

★ これを実行するとリポジトリのプロジェクトが 6000.3 に上がる (下の「Editor のバージョン」)。

sim を上のコマンドで起動してから、Mac 側でプレイヤーを起動する:

```bash
open -n unity/MinicarSim/Build/MinicarSim.app --args -rosip 127.0.0.1 -rosport 10000
```

Editor の Play モードで繋ぐなら、`Robotics → ROS Settings` を ROS IP `127.0.0.1` /
port `10000` にして `Assets/Scenes/Minicar.unity` を Play する。
どちらも公開ポートが localhost に出ているので、この指定で中継に届く。

経路はここまで実測済み (2026-10-24):

- 中継は `Starting server on 0.0.0.0:10000` で待ち受けた。
- Mac から `nc -z 127.0.0.1 10000` が成功した (公開ポート経由で届く)。
- 中継は**待ち受け専用**で、Unity 側へ繋ぎ返さない。0.7.0 (`main-ros2`) の
  ソースには `socket.connect(` が無く `server.py` の `accept()` だけなので、
  双方向のやり取りは Unity が張った 1 本の TCP の上で行われる。
  → Unity 側のポートをコンテナから見せる必要はない。

- 画像が `/camera/image_raw` に **30 Hz** (320×216 bgr8) で流れ、
  `arrow_detector` が購読した。中継のログは `Connection from 172.18.0.1` →
  `RegisterPublisher(/camera/image_raw, ...) OK`。
  プレイヤーはプロジェクトの**複製**から 6000.3.3f1 のバッチモードで
  `MinicarBuild.SetupAndBuild` を通して作った (リポジトリのプロジェクトを 6000.3 に上げないため)。

★ バッチモードのビルドには Unity Hub でのサインインと Personal ライセンスの
有効化が要る (無いと `No valid Unity Editor license found` で exit 198)。

★ `docker exec <名前> bash -lc '...'` のような非対話のシェルは `.bashrc` を読まないので
`ros2` が見えない。`docker exec <名前> /entrypoint.sh bash -c '...'` で入る。

### Editor のバージョン

Mac に入っているのは **6000.3.3f1**、プロジェクトの指定は **6000.0.83f1**
(`unity/MinicarSim/ProjectSettings/ProjectVersion.txt`)。Unity Hub のカタログに
6000.0.83f1 は出てこない (6000.0 系は 6000.0.85f1 が最新として並ぶ)。

初めて開くとプロジェクトが 6000.3 にアップグレードされ、元には戻せない。
`Packages/manifest.json` の ROS-TCP-Connector は git 依存
(`ROS-TCP-Connector.git#v0.7.0`) なので、初回に開くときはネットワークが要る。
