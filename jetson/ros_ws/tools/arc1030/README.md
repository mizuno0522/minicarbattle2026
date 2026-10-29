# 衝突を防ぐ 3 点の sim A/B (2026-10-30)

台帳 #116。sim m05real・`outer_u`・3 周を、条件を 1 本ずつ交互に 10 本ずつ流す。

- `run.sh <tag> <周> <timeout> [launch 引数]`: 1 本走らせて採点 (`res_<tag>.json`) と録画。`common.txt` が既定の引数。
  パス `D=` は Jetson の `~/ros_ws/scratchpad/sim_real1012` を前提にしている。
- `arc_ab3.sh`: A=従来の前方制限、B=弧 (`front_arc`)、C=従来+衝突の閾値 20。末尾の数字が v_max。
  速度の式は車も見積もりも 9.0×(thr−0.045) (実機 10/29)。yaml を一時的に書き換え、最後に front_arc true・閾値 15 に戻す。
- `agg3.py`: 条件ごとの集計 (タイム・壁・救済・強制ブレーキ・衝突検出)。
