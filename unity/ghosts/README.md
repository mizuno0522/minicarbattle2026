# ゴーストの記録 (unity/race_ghost.sh の相手)

`race2.sh` などが書く `~/.ros/log/race2_pose_<ドメイン>.csv` の自車列 (t, x, y, yaw, v) を、そのまま相手の走りとして再生する。

| ファイル | 走り | スタート | 3 周の合計 | 使い方 |
|---|---|---|---|---|
| `yellow_pp_safe_line3.csv` | 黄 PP・safe (2 台レース中、青がライン 2 の後ろ) | ライン 3 | 38.70 s | 既定。青はライン 2 (`BLUE_AHEAD_M=2.047`) |
| `yellow_pp_safe_line2_solo.csv` | 黄 PP・safe (単独) | ライン 2 | 39.60 s | `GHOST_CSV=...line2_solo.csv BLUE_AHEAD_M=3.847` (青がライン 3) |

- ゴーストは押されても記録どおり走る (接触すると青だけが半分の衝撃を受ける)。単独の記録は前の車に反応しない。
- 記録の最後はゴール後にその場で止まる。
