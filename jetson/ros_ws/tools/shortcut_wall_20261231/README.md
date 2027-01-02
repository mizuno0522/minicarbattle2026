# 近道の出口で壁に触れる件の分析 (2026-12-31〜2027-01-02)

結果は PR 23 で main に入れた (`route.yaml` の `next_near` と `line_next_near.yaml`)。原因・対策・走らせ方のまとめは [line_sight_eval.md の 1c](../../../../docs/line_sight_eval.md)。
ここには、そこへ至るまでの道具、試した線、全部の走行の結果を置く。**すべて sim。実車では走らせていない。**

## 置いてあるもの

| ファイル | 中身 |
|---|---|
| `sweep.py` | 設定の案 x 車のずれ を ROS なしの sim でまとめて走らせる。案とずれの一覧は `--list` |
| `analyze.py` | 開口からの距離ごとに、横ずれ・舵・推定のずれと、出口のすき間との相関を出す。**原因の場所を見つけた道具** |
| `make_lines.py` | 走った記録の平均の横ずれから、逆側へずらした線を作る |
| `line_gap.py` | 線の上をずれなく走れた場合の、壁とのすき間 |
| `ros_run.sh` / `ros_compare.py` | 本物の ROS 2 で 3 つの案を交互に走らせる / 比べて図にする |
| `check_launch.py` | 線ごとの値が `next_near` のときだけノードに届くか |
| `common.py` | 上の道具で共通の部分 |
| `lines.yaml` | 直す前の線 (`near_old`) と試した線 7 本 (`ln_*`)。採用は `ln_a3` |
| `walls.npy` | sim のコースの壁の線分 (`line_gap.py --walls` で作り直せる) |
| `results/sweep.csv` | ROS なしの sim の 426 本。1 行が 1 本 |
| `results/ros_runs.npz`, `ros_res.txt` | 本物の ROS 2 の 15 本の走行の記録と採点 |
| `results/compare.png` | 直す前と後の走った道 |

ROS なしの sim の 1 本ごとの走行の記録 (全部で約 190 MB) は入れていない。`sweep.py` で作り直せる。

## 使い方

要るもの: Python 3.10 以上、numpy、PyYAML、opencv-python、図は matplotlib。走らせた記録は `/tmp/shortcut_wall` に出る (`SHORTCUT_WALL_OUT` で変えられる)。

```bash
python3 sweep.py --case base,a3c,a3cz2 --dev nom,late --seeds 4
```

```bash
python3 analyze.py /tmp/shortcut_wall/base_nom --line near_old --plot /tmp/shortcut_wall/path.png
```

```bash
python3 ros_compare.py
```

`ros_run.sh` はコンテナの中で、ビルドしてから使う。`vehicle_m05real.yaml` を一時的に書き換えるので、ほかの走行と並べて流さない。

## sweep.csv の読み方

- `batch`: 走らせた回 (sw → sw3 → sw4 の順)。`case` と `dev` は `sweep.py --list` の名前。元の名前が分かりにくいものは付け直した
- `exit1〜3_cm`: 近道の出口の壁とのすき間 (周ごと)。`other_*`: それ以外で一番狭い所。`hits`: 接触の数
- `finished` が空の行 (sw) は、完走かどうかを残していなかった。2・3 周目のタイムは記録から出した値で、0.1 秒ほどの粗さがある (1 周目は出せないので空)

どれも版 243fb57 での値。**今の main で流すと同じ値にはならない** (sim は乱数の種が同じでも、コードが変われば結果が変わる)。1/2 の main (9e3a5b1) では、`base` も `a3cz2` も 1 周が約 0.3 秒遅く出た (各 2 本)。案どうしは同じ版で比べる。

## 試して分かったこと

- 触れた場所ではなく、ずれが始まった場所を直す。線の入口側だけ直した `ln_in5` は効き、出口側だけの `ln_out5` は効かなかった
- 速さを落とすだけ (`vmax2.6`・`ay3.5`・`z`) ではすき間がほとんど増えない。舵が右いっぱいで、回る円が変わらないため
- 先読みを伸ばす (`hz2.5`) と今の条件では効く (平均 15 cm)。線の修正 + 追従で同じだけ効いたので採らなかった
- 一番速い `a3c` は、舵が見込みより 0.05 秒遅い車 (`late`) で接触 21 回、1 本は完走できなかった。このため 2.0 m/s の上限を足した `a3cz2` にした
- 舵の遅れを実測して `steer_tau_s` に入れた場合 (`a3ct`・`a3cz2t`) は、どちらも接触 0。実測できたら上限を外せる見込み
