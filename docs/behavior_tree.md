# BehaviorTree の構造と拡張

実装: `minicar_behavior/scripts/race_tree.py` (構造) + `bt_behaviors.py` (ノード)
ライブラリ: **py_trees** (ROS 2 Humble では `ros-humble-py-trees`)

---

## ツリー全体

```
RaceRoot (Selector, reactive)
│
├─ 1. NotRunning ──────────────────── Sequence
│     ├─ Inverter(IsRunning)          /run=false または走行終了
│     └─ StopVehicle(disarm=true)     停止 + ESCディスアーム
│
├─ 2. ParkingChallenge ────────────── Sequence (✎ 2026-09-28: 脱出より上。引き継ぐまでは不成立)
│     ├─ IsParkingPhase               決勝3分経過
│     └─ ParkingSelect (Selector)
│           ├─ AlreadyParked          駐車完了 → 停止を維持
│           └─ ParkingManeuver (Sequence)
│                 ├─ IsParkingReady   parking_controller が枠の手前 (L1 を東へ) で引き継ぐ / 引き継ぎ済み
│                 └─ RunParking       地図と自己位置でのバック駐車 (横向き)
│
├─ 3. StuckRecovery ───────────────── Sequence
│     ├─ IsStuck                      0.8秒で発火 (救済ラインは3秒)。★脱出の完了まで保持 (下の注)
│     └─ RunRecovery                  recovery_controller を起動 (既定: まっすぐ後退 → MPPI で前進)
│
├─ 3b. WrongWayTurn ───────────────── Sequence (2026-09-28)
│     ├─ IsTurnaround                 route_guide の wrong_way が 0.7 s 続いた (ルートから 0.6 m 以内)
│     └─ RunTurnaround                turnaround_controller (全舵の前後進で ±45° まで戻す、8 s で打ち切り)
│
└─ 4. RaceDrive (Selector, reactive)
      │   ★ 各区間の枝は「経路計画 (Plan) → 反応制御」の順 (_planner_first)。
      │     Plan は _plan_leaf = IsFusionHealthy ∧ IsPlanValid ∧ 追従器
      │     (use_mppi: mppi、不健全なら path_follow に縮退。下の節を参照)
      │
      ├─ Tunnel ────────── IsZone(TUNNEL)
      │                    ├─ Plan                → mppi         [TUNNEL_PLAN]
      │                    └─ (fallback)          → wall_follow  [TUNNEL_TOF]
      │
      ├─ OvertakeOrFollow  IsOpponentAhead(決勝) → overtake     [OVERTAKE]
      │                    ★ overtake_via_mppi: true (既定) ではこの枝は入らず、
      │                      追い越しは overtake_gate → /overtake/offset → mppi
      │
      ├─ ArrowGate ─────── IsZone(ARROW_GATE) ∧ IsFinal
      │                    HasArrowDirection / SetGateDirection
      │                    ├─ Plan                → mppi         [ARROW_PLAN]
      │                    └─ (fallback)          → lane_follow  [ARROW_GATE]
      │
      ├─ NarrowRoad ────── IsZone(NARROW)
      │                    ├─ Plan                → mppi         [NARROW_PLAN]
      │                    ├─ IsLaneValid         → lane_follow  [NARROW_CAM]
      │                    └─ (fallback)          → wall_follow  [NARROW_TOF]
      │
      ├─ LowMuZone ─────── IsZone(MU_CHANGE)   Plan [MU_PLAN]    / lane_follow [MU_CHANGE]
      ├─ RoughRoad ─────── IsZone(ROUGH)       Plan [ROUGH_PLAN] / lane_follow [ROUGH]
      ├─ SlopeShortcut ─── IsZone(SLOPE)       Plan [SLOPE_PLAN] / lane_follow [SLOPE]
      │
      ├─ LightDisturb ──── IsZone(LIGHT_DISTURB)
      │                    ├─ Plan                → mppi         [LIGHT_PLAN]
      │                    ├─ IsLaneValid(+0.1)   → lane_follow  [LIGHT_CAM]
      │                    └─ (fallback)          → wall_follow  [LIGHT_TOF]
      │
      ├─ PlannedDrive ──── Plan (use_planner)    → mppi         [PLANNED]
      │                    通常路の大半はここ。縮退時は path_follow [PLANNED_PP]
      │
      ├─ NormalDrive ───── IsLaneValid           → lane_follow  [LANE_FOLLOW]
      │
      └─ FallbackToF ────────────────────────────→ wall_follow  [FALLBACK_TOF]
```

`[ ]` 内は `/behavior/state` に流れるラベル。

### 経路計画の枝 (PlannedDrive) と追従器の選択

`use_planner: true` のとき、ギミック枝の下・反応制御 (lane/wall follow) の
上に **PlannedDrive** が入る。フュージョン格子に測距が寄与していて
(`plan_min_sources`) 経路が有効なら、この枝で走る。各区間の枝も同じ
`_plan_leaf` を通るので、追従器の選択は常にこの 1 か所で決まる。

```
PlannedDrive ─── Sequence
  ├─ IsFusionHealthy
  ├─ IsPlanValid
  └─ Follower (Selector)              use_mppi: true のとき
        ├─ Sequence
        │    ├─ IsMppiHealthy          /mppi/healthy が True かつ途絶なし
        │    └─ ActivateController(mppi)            [PLANNED]
        └─ ActivateController(path_follow)          [PLANNED_PP]  ← 縮退
```

`use_mppi: false` なら Follower は `path_follow` (Pure Pursuit) だけになる。

> ✎ 9/27 夜 (Jetson `~/ros_ws` で検証中・main 未取り込み): `use_mppi: true` では
> **IsPlanValid を MPPI の枝から外し、縮退先 (path_follow) の条件だけにする**。
> MPPI は `/plan` を使わず参照線と局所格子で解き、障害物も自分で避ける。
> 前に他車がいて `/plan` がふさがった瞬間に反応制御へ落ち、当たっていたため。
> 形は `IsFusionHealthy → Selector[ IsMppiHealthy→mppi , IsPlanValid→path_follow ]`。
> 既知の課題 (2026-09-28 sim、✎ 対応しない ── ユーザー判断: MPPI がまともに走れれば良く、PP は錬成の相手役なので多少荒れても問題ない): **PP の枝は④滑り板の北東の角で経路計画がふさがり、壁沿いへ落ちて迷う**。
> sensor_fusion は滑り板の境界を仮想の壁 (keepout) として格子に置くが、北東の角では滑り板の箱の角と外周の斜めの
> 壁のすき間が約 0.49 m しかなく、参照線は箱の角から 0.09 m (壁の余裕 0.40 m に押されて)。PP が角を内側へ切ると
> local_planner の円弧 15 本すべてが不可 (`blocked`) → IsPlanValid 不成立 → lane_follow (予選はカメラ無し) →
> **FallbackToF の wall_follow が広い区間で仕切りの先端を回り込み、南の L3 へ迷い込む** (PP・safe 単独 3 周で 83〜116 s、
> 壁接触 5〜19)。MPPI の枝は /plan を見ないので起きない。sim から真値を外した 2df78d2 から (その前は 40.5 s で
> 通る。二分探索)。keepout を切ると PP は 43.12 s・接触 0。参照線を滑り板からも 0.30 m 離す案 (壁と箱の間の中央へ)
> は、すき間が足りず改善しきれなかった (線 2 76.3 s・壁沿い 10 回)。対策の候補: ① local_planner で keepout の
> 境界を硬い壁でなく費用として扱う (格子で keepout と超音波・ToF が同じ 99 なので値を分ける必要がある)、
> ② 経路計画がふさがっても参照線が有効なら、壁沿いではなく参照線を PP で追う縮退を挟む、③ 北東の角だけ keepout を
> 置かない。PP は MPPI が不健全なときの縮退先でもあるが、本命は MPPI なので候補は記録にとどめる。

`overtake_via_mppi: true` のとき OvertakeOrFollow 枝は外れ、追い越しは
MPPI + `overtake_gate` (`/overtake/offset`) が受け持つ。

---

## 設計上の決定

### すべて `memory=False` (リアクティブ)

Selector も Sequence も毎ティック条件を先頭から再評価する。
走行中でも「スタックした」「3分経過して駐車フェーズに入った」
といった事象に即座に反応できる。

`memory=True` にすると、一度走り出した枝が完了するまで
上位の条件が無視される。レースでは致命的なので使っていない。

### 条件ノードは副作用を持たない

`Condition` は SUCCESS/FAILURE を返すだけ。
リアクティブ Selector が枝を評価する過程で複数の条件が走るため、
条件ノードが状態を書き換えると意図しない副作用が出る。

### 出力はティック終了時に1回だけ publish

`BTContext.begin_tick()` で出力をリセットし、
ツリーが値を書き込み、`end_tick()` で publish する。

こうしないと、Selector が枝を試す過程で
「一瞬だけ別のコントローラ名が流れる」ことがあり、
コントローラがアクティブ/非アクティブを高速に往復してしまう。

### 最後の枝は必ず何かを出力する

`FallbackToF` には条件がない。カメラが完全に死んでも、
左右ToFが両方無効でも、`wall_follow_controller` は `v_min` で直進する。

**止まると3秒で救済扱い**になりペナルティが付くため、
「わからないなら止まる」ではなく「わからなくても進む」設計にしている。

### 優先度の根拠

| 順位 | 枝 | 理由 |
|---|---|---|
| 1 | NotRunning | 安全。人が止めたら必ず止まる |
| 2 | ParkingChallenge | +2周。**駐車の制御器が枠の手前で引き継いだ後だけ** 成立 (IsParkingReady) |
| 3 | StuckRecovery | 3秒で救済 + ペナルティ。時間制約が最も厳しい |
| 3b | WrongWayTurn | 逆向きにされた → 切り返し |
| 4 | RaceDrive | 通常走行。内部で 他車 > 各ギミック の順 |

✎ 2026-09-28: 駐車は **地図と自己位置でのバック駐車** (規約: 枠へのアプローチはバックのみ、頭から入れると駐車に
ならない)。枠の長手に沿って横向きに止める縦列駐車 (縦向きだと奥行き 50 cm に前後 3 cm しか余らない)。
駐車のフェーズに入っても、枠の手前 (L1 を東へ) に来るまでは IsParkingReady が不成立で下の脱出・通常走行へ
落ちる (駐車に入った瞬間の位置はコースのどこでもあり得る)。引き継いだ後は脱出・切り返しより上 (バック中の
北向き・止まって舵を切る間を、逆走・スタックと取り違えない)。駐車の制御器は、枠の外で「下がれない」
(隣の枠へバックしてくる車にふさがれた) を完了にせず止まって待つ。

★**スタックは脱出が終わるまで保持する** (2026-09-28、`bt_context.update_stuck`)。判定を毎ティック作り直すと、
脱出を始めた結果で入力が変わって解けていた (判定E は衝撃の 1 ティックだけ、判定A/B は脱出の PRESET の指令 0 で、
判定D は後退で速度が出た瞬間に False)。ゴースト B3 ではこれで脱出が 0.1 s で打ち切られ、壁際で自動復帰を 45 回
くり返した。解くのは脱出の完了 (`clear_stuck`)・走行停止・上限 `stuck_latch_max_s` (7 s) のとき。
切り返し (2b) の間はスタック判定を止める (前後進のくり返しで判定C が立つため)。
試験は `test_stuck.py` (本物の BTContext とツリーで、脱出を始めた結果の入力の変化まで通す)。

**他の車の後ろで待つ** (✎ 2026-09-28): MPPI が他の車の後ろについている間 (`/mppi/follow_state`、途切れても
1.5 s) は、スタック判定 A (車輪が回らない)・B (進まない)・C (前後進のくり返し)・D (止まったまま) を止める。
衝突 E は止めない。上限 12 s。⑤狭い道で前の車の後ろで少し待つと D でスタックとして後退していた。
**⑤で前の車が動かないとき** (イリーガルな入り直し): 狭い道とその手前 (`narrow_block_box`) で、後ろについた
まま自分が 4 s 止まり続けたら、もう一方の車線へ乗り換える指示 (`/route/lane_swap`、route_guide が矢印の決定より
優先して乗り換える) と下がる距離 (`/behavior/recovery_back_m`、狭い道の手前 x 6.5 まで 0.4〜2.5 m) を出して
脱出へ (理由 `narrow_blocked`、脱出の保持は 12 s まで)。前の車の推定速度は使わない (止まっている車でも
ちらつく)。前の車が動いていれば自分もついて動くので、4 s 止まり続けること自体が「動かない」の印。
駐車のフェーズでも、駐車を引き継ぐまでは判定を効かせる。

**脱出の方式** (`recovery_controller.recovery_style`): 既定 `back_then_mppi` = 舵 0 で 0.40 m まっすぐ下がり
(後方超音波が塞がる・1.5 s でも終わり)、前進の立て直しは MPPI に任せる (ユーザー方針・自動運転AIチャレンジと同じ分担)。
従来の「舵を切って下がり回頭 → 前進で確かめる」は `legacy`。AIチャレンジ 2026 実機決勝 F1 の仕様
(連続したら後退を延ばす・後退中の小さな舵・後方の確認 N1・ストール見張り) は `back_*` の設定で入れられる (既定は無効。
sim の壁詰まり 4 場面では働く場面が無く、0.6 m 下がるぶん遅かった ── 設計記録 #62)。

`RaceDrive` の内側では、他車枝 (`OvertakeOrFollow`) を
トンネルの次・他のギミック枝より上に置いている。他車回避を最優先の
走行行動として扱うためだが、トンネル(視界喪失)だけは他車枝より上のままにした
(暗闇では追い越しの空きを見切れないので、まず壁沿いで安全に抜ける)。
コントローラ優先度は `PRIORITY_OVERTAKE=70` で、wall_follow(60) と parking(90) の間。

---

## ロジックの検証

ROS も実車もなしでツリーの分岐をテストできる。

```bash
python3 jetson/ros_ws/src/minicar_behavior/scripts/test_tree.py
```

```bash
# 各シナリオでツリーのどの枝が通ったかも表示
python3 jetson/ros_ws/src/minicar_behavior/scripts/test_tree.py -v
```

26シナリオを検証している (停止条件・スタック優先度・駐車・全ギミック区間・
カメラ全損時のフォールバック・脱出後の復帰・決勝の他車追い越しと予選での素通り)。
**ツリーを変更したら必ずこれを通してから実車に載せること。**

`test_tree.py` は `minicar_msgs` をスタブに差し替えてから
`race_tree` を読み込むので、ROS環境がない PC でも動く。

---

## 実行時のデバッグ

```bash
# 現在の行動ラベル
ros2 topic echo /behavior/state
```

```bash
# ツリーの状態 (訪問したノードのみ、2Hz)
ros2 topic echo /behavior/tree_ascii
```

```bash
# GUI ビューア (別途 apt install ros-humble-py-trees-ros-viewer)
ros2 run py_trees_ros_viewer py-trees-tree-viewer
```

行動が遷移するたびにログにも出る:

```
[behavior_tree_node]: 行動遷移: lane_follow → wall_follow
```

---

## 枝を追加する

例: 「他車が前方にいたらオーバーテイクする」枝を決勝用に追加する場合。

1. **条件ノード**を `bt_behaviors.py` に追加

```python
class IsBlockedByVehicle(Condition):
    """前方に他車がいて、かつ横に抜ける余地がある。"""

    def check(self):
        if not (0.2 < self.ctx.front_dist < 0.8):
            return False
        if self.ctx.lane is None or not self.ctx.lane_valid:
            return False
        return max(self.ctx.lane.left_margin_m,
                   self.ctx.lane.right_margin_m) > 0.35
```

2. **コントローラ**を `minicar_control` に追加
   (`ControllerBase` を継承、`controller_name='overtake'`)

3. `controller_names.py` に `CTRL_OVERTAKE = 'overtake'` を追加

4. `race_tree.py` の `RaceDrive` に枝を挿入
   (ギミック区間より下、`NormalDrive` より上が妥当)

5. `test_tree.py` にシナリオを追加して通す

---

## パラメータ

`minicar_behavior/config/behavior.yaml`

| パラメータ | 既定 | 意味 |
|---|---|---|
| `tick_rate_hz` | 20.0 | BTのティック周期 |
| `lane_min_confidence` | 0.25 | `IsLaneValid` が要求する最低信頼度 |
| `use_planner` | true | 経路計画の枝 (PlannedDrive) を入れる |
| `use_mppi` | **true** | 追従器を MPPI にする。false で Pure Pursuit (`path_follow`) のみ (A/B 用)。起動引数 `use_mppi:=false` でも上書きできる |
| `overtake_via_mppi` | true | 追い越しを MPPI + 幅ゲートに委ねる (false で `overtake_controller`) |
| `plan_min_sources` | 1 | 格子に寄与した測距センサ数の下限 |
| `plan_on_ticks` / `plan_off_ticks` | 3 / 6 | 経路追従への切替・復帰のヒステリシス |
| `stuck_time_s` | **0.8** | 動かないと判断するまでの時間。救済ラインは3秒 |
| `stuck_speed_threshold` | 0.08 | これ未満の車輪速は「動いていない」[m/s] |
| `stuck_cmd_threshold` | 0.20 | この速度以上を指令しているのに動かないと判定対象 |
| `stuck_position_delta_m` | 0.06 | 1.6秒でこれ未満しか進まなければスタック |
| `oscillation_count` | 4 | 2秒窓での前後進反転回数。規定のスタック定義に対応 |
| `stuck_latch_max_s` | 7.0 | 脱出中のスタック保持の上限。recovery_controller の total_timeout_s (6.0) より長く |
| `wrong_way_time_s` / `wrong_way_max_offset_m` | 0.7 / 0.6 | 逆向きがこれだけ続き、ルートからこれ以内なら切り返し |
| `turnaround_max_s` / `turnaround_cooldown_s` | 10.0 / 3.0 | 切り返しの保持の上限と、終わった後の再発火の抑止 |
