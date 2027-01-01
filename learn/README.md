# はじめての ROS 2：小さな車 mini

ROS 2 をはじめて使う人のための、画面の中の小さな車です。本物の車も、カメラも LiDAR も要りません。
3 つのノード（小さなプログラム）が値を受け渡して、コースを走ります。

| ノード | 役目 | 受け取る | 送る |
|---|---|---|---|
| `/car` | 画面の中の車とセンサー | `/cmd_vel` | `/odom`（場所）、`/scan`（まわりの距離） |
| `/follower` | 走り方を決める | `/odom` | `/drive_cmd` |
| `/guard` | 前が近いと止める | `/drive_cmd`、`/scan`、`/run` | `/cmd_vel` |

実車 M-05 のプログラム（`jetson/ros_ws`）とは別のもので、実車のビルドには入りません。

## 1. 準備

どちらか 1 つを選びます。

**ROS 2 Humble が入っている Ubuntu 22.04**

```bash
git clone --depth 1 https://github.com/mizuno0522/minicarbattle2026.git
cd minicarbattle2026/learn
source /opt/ros/humble/setup.bash
```

**Docker（Mac や Windows でも）**

```bash
git clone --depth 1 https://github.com/mizuno0522/minicarbattle2026.git
cd minicarbattle2026/learn
docker run -it --rm --name mini -v "$PWD":/learn -w /learn ros:humble-ros-base bash
```

## 2. 組み立てて、起こす

```bash
colcon build --base-paths mini
source install/setup.bash
ros2 launch mini mini.launch.py
```

`/car`、`/follower`、`/guard` の `started` が出れば成功です。車は、スタートの合図を待っています。

## 3. スタートの合図を出す

もう 1 つターミナルを開きます。

- Ubuntu：`cd minicarbattle2026/learn` のあと `source /opt/ros/humble/setup.bash` と `source install/setup.bash`
- Docker：`docker exec -it mini bash` のあと `source /opt/ros/humble/setup.bash` と `source install/setup.bash`

```bash
ros2 topic pub --once /run std_msgs/msg/Bool "{data: true}"
```

1 周すると、はじめのターミナルに「1 周 30.5 秒」のように出ます。

## 4. のぞいてみる

```bash
ros2 node list                       # だれが起きている？
ros2 topic list                      # どんな値が流れている？
ros2 topic echo --once /odom         # いまの場所は？
ros2 topic hz /scan                  # 1 秒に何回流れている？（止めるときは Ctrl+C）
ros2 param set /follower speed 2.0   # 走りながら速くする
```

見るだけの命令は、まちがえても何もこわれません。起こしてすぐは、まだ見つからないことがあります。数秒待って、もう一度打ってください。

## 5. こわれた車を直す

道に箱が落ちています。起こし直して、合図を出すと、ぶつかります。

```bash
ros2 launch mini mini.launch.py fault:=name   # 安全の係がいるのに、ぶつかる
ros2 launch mini mini.launch.py fault:=slow   # これも、ぶつかる。原因は別
```

<details><summary>name の答え</summary>

`ros2 node info /guard` を見ると、`/scan` ではなく `/scan_front` を待っています。`ros2 topic info /scan_front` の送り手（Publisher）は 0。
値が一度も届かないので、「前はずっと空いている」と思いこんでいました。エラーは出ません。

実車でも同じことがありました。前の超音波センサーを外したあと、そのトピックを待っていた減速のしくみが、気づかれないまま効いていませんでした。
</details>

<details><summary>slow の答え</summary>

`ros2 topic hz /scan` が 0.4。2.5 秒に 1 回しか届かないので、古い距離を見て走っていました。
起こし直して合図を出したら、ぶつかる前に `ros2 param set /car scan_rate 10.0` を打つと、箱の手前で止まります。
</details>

## 6. 中を読む

どれも短いプログラムです。この順がおすすめです。

1. [guard.py](mini/mini/guard.py)：受け取って、考えて、送る
2. [follower.py](mini/mini/follower.py)：線の少し先を見てハンドルを決める
3. [car.py](mini/mini/car.py)：車の動きと、距離の計算
4. [mini.launch.py](mini/launch/mini.launch.py)：3 つをまとめて起こす

車の動きは、学ぶために簡単にしてあります。ここでの速さやタイムは、実車の目安にはなりません。
