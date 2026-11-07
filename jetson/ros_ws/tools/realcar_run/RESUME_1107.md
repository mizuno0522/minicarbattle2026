# 再開メモ（11/7 夜 21:4x 作成）— 使用量の上限で止まったら、ここから続ける

予選: 11/8 練習 9:40〜10:10（実質 10 分）・予選 16:00。朝の手順は `MORNING_1108.md`、コマンドは `q.sh`。
ユーザー指示: 段ごとに sim で 10 本連続成功（完走・救済・壁・接触・強制ブレーキ・スタック検出すべて 0）、v3 → v2 → v1 の順。
救済・強制ブレーキが出たら **なぜを 5 回** で真因に対策（設定値で蓋をしない）。確認は不要・都度 1 行で状況を知らせる。
設計記録（アーティファクト https://claude.ai/artifact/GW3kdMn97G5meRQFM9FHXL 、作業ファイル
`~/ros_ws/scratchpad/realcar_run/design_record_v283_work.html` (v2.83 Version 114 の写し。新しく直す前は Artifact read で最新を取り直す)）に
なぜなぜ（現在地タブ）・DRBFM（10/12→11/8 タブ）・速度マップを追記している。

## 1. いま走っているもの（Jetson で勝手に進む）

- `scratchpad/sim_real1012/qab3.sh`（舵のむだ時間の補償 0.10 の A/B、段 2 → 段 3 を 3 本ずつ）→ 結果 `qdc2.log`・`qdc3.log`
  - 段 2 は 3/3 クリーン（62.9〜64.2 s・すき間 12〜14 cm）、段 3 の 1 本目 51.15 s クリーン（すき間 13.6 cm）
- 終わると自動で `qfinal6.sh`（最終構成で v3 → v2 → v1 を 10 本連続）→ 結果 `qv3.log`・`qv2.log`・`qv1.log`（最後に `FINALDONE`）
- 1 本 2〜3 分。ある段で失敗するとその段は止めて次の段へ。
- RViz（外から立てた）: `viz_loop.sh`（sim_viz を car_frame:=base_link_truth、truth_tf.py）・rviz2 はドメイン 61。nice +19。

確かめ方: `tail -3 ~/ros_ws/scratchpad/sim_real1012/qv*.log` / 失敗の解析は `~/ros_ws/scratchpad/sim_real1012/ev.py <tag>`（事象の位置・速さ・目標・舵）、
`perr.py <tag>`（融合の位置誤差の格子）、`vcmp.py <tag>`（融合と真の速さ）。★解析の python は `source /opt/ros/humble/setup.bash; source ~/ros_ws/install/setup.bash` してから。
★pgrep/kill のパターンは `^bash /home/jetson/ros_ws/scratchpad/sim_real1012/q10r\.sh$` のように行頭から絞る（自分のシェルに当たって落ちた）。

## 2. 最終構成（今夜の真因の対策。どれも実機は未走行）

| 対策 | どこ |
|---|---|
| スロットル → 速さを 1 つの式 **12×(thr−0.060)**（実機 10/29 の定常）から見込み・見積もりへ | `standby.sh` CAR_GAIN/CAR_OFF、`q.sh` は CAR_GAIN=12.0 CAR_OFF=0.060。race.launch/hw.launch に `rpm_model_esc_gain`・`rpm_model_fwd_offset` |
| 融合の窓の速さの植木算 | `minicar_fusion/scripts/sensor_fusion.py` cb_wheel |
| 車輪速の窓 0.3 s を rpm_model なら 0（融合の速さの 0.1〜0.2 s の遅れ） | `minicar_bringup/launch/race.launch.py` |
| 通路で横だけ直す `match_along_min_gain 0.0005` | `q.sh` QFIX |
| 傾きフィルタ 0.7 度（TILT=） | `standby.sh`・`stop_all.sh`・`q.sh` |
| 経路 **outer_u2** | `q.sh` ROUTE_Q |
| 強制ブレーキ: 「切って、まっすぐ」・曲率を横加速度 7.0 で制限・速さは融合 | `minicar_control/scripts/cmd_arbiter.py`、`minicar_control/config/vehicle_m05real.yaml` |
| 減速の見込み `decel_ff: true` | 同上 |
| 舵のむだ時間の補償 `delay_comp_s 0.10` | `minicar_planning/config/vehicle_m05real.yaml` |
| 不採用: 空転の解除・速度の下限（既定 0 に）、正面 ±12 度の除外、静的 0.95 度、床フィルタ動的版、壁の余裕 wall_inf_m 0.35（段 2 を悪くした） | |

sim の引数（qfinal6.sh の EXTRA/SPD と run_f.sh の FARGS）がこの構成の写し。

## 3. 朝までに残っていること（順に）

1. `qv3/qv2/qv1.log` を読む。失敗があれば なぜ 5 回 → 真因の対策 → その段をやり直し（★1:00 で打ち切り、10 本連続が通った一番上の段を予選の上限に）。
2. 設計記録に追記: #123 の結果・なぜなぜ表に「車輪速の窓」「U ターン入口のすき間（壁の余裕は不採用）」「狭い道の蛇行 → むだ時間の補償」、
   DRBFM（10/12→11/8）に窓・むだ時間・壁の余裕（不採用）の行、速度マップ（段 3 の最速クリーン qdc3_v3_1 などで作り直し:
   `python3 scratchpad/sim_real1012/speedmap_block.py q7_v3_1 <後の tag> <out.html> outer_u outer_u2`）。
3. `MORNING_1108.md` の「0. 夜の sim の結果」の表を埋めて SendUserFile で送る。
4. ★実機の静止確認（sim を止めてから。sim の run.sh は実機のブリッジも止める）: `pkill` せず、走っている q10r/run_f を待つか止める →
   `bash q.sh prep` → 出力に `スロットル → 速さ: 12.0×(thr−0.060)`・`傾きフィルタ: 前下がり 0.7 度`・`式 esc、esc 傾き 12.0`・
   `OK: …outer_u2…11/7 の対策入り` → `DRY=1 bash q.sh 1` → `bash stop_all.sh`。車は動かさない（go を出さない）。
5. メモリ（minicar-sim-qualify-rootcause-1107.md）を最終の結果で更新。コミット・push はユーザーが頼んだときだけ。

## 4. 結果の早見（21:45 時点）

- 段 1（v1.0、outer_u）: 7 本連続のあと 1 本スタック検出（植木算・窓の前の構成）。最終構成ではまだ
- 段 2（v2.0、outer_u2）: むだ時間の補償ありで 3/3（62.9〜64.2 s）
- 段 3（v3.0、outer_u2）: むだ時間の補償ありで 1 本目 51.15 s・すき間 13.6 cm
- 1 周の長さ: 実際に通った線 40.2〜40.5 m、参照線 38.46 m、ひもを張った最短 36.84 m（1.1 倍。1.5 倍は私の計り間違い）
- 22:1x 段 3 (qv3_v3_3) で強制ブレーキ 1 回 → 未解析 (ev.py qv3_v3_3)。段 2 は 8/10 まで連続。
- ★11/8 1:30 完了: 段 1・2 10/10、段 3 5/6 (強制ブレーキ 1 回・未解決)。実機 prep OK (race.launch の型の不具合を直した)。設計記録 Version 115・朝のシート送付。残り: 段 3 の強制ブレーキの真因 (任意)、コミット (頼まれたら)。
- ★11/8 1:4x 段 3 の強制ブレーキの なぜ 5 回: 照合の前後の補正を速さへ返す (obs_match_gain 0.3) が位置の修正を速さのはね (+0.34 m/s) にしていた → qmg.sh (0 の A/B、qmg3.log) → qfinal7.sh で v3→v2→v1 を 10 本連続 (qu3/qu2/qu1.log、通れば obs_match_gain 0.0)。採用なら q.sh の QFIX に obs_match_gain:=0.0 を足し、実機 prep で読み返す。race.launch/fusion.launch に引数を追加済み (既定 0.3)。
★11/8 2:01 obs_match_gain 0 (照合の補正を速さへ返さない) で段 3 も 10 本連続 (50.3〜52.7 s)。q.sh QFIX に追加済み。続き: qu2/qu1 → rec_fast.sh (RViz 録画、videos/qrec_v3_*.mp4) → コミット＆push (ユーザー依頼済み)。
★11/8 2:2x 段 2 の 7 本目で接触: L3 東行き・坂の切れ目越しに L2 へ再位置決めが 2.57 m 飛んだ (適合度 0.81・2 番目 0.65)。なぜ 5 回: 再位置決めが推測航法との整合 (車は瞬間移動しない) を見ていない → sensor_fusion reloc_jump_base_m 0.5・reloc_jump_per_m 0.2 (最後に照合が当たってから走った距離 × 20%、衝撃の後と走る前は除く、既定で有効)。qfinal8.sh で v3→v2→v1 をやり直し (qt3/qt2/qt1.log) → rec_fast.sh → コミット＆push。
