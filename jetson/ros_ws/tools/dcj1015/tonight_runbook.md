# 10/16 夜 実機手順 (ダブルカルダン後の舵の確かめ → 外周 → 近道)

下書き: 10/16 朝 (Claude)。sim の根拠は night/summary.md。★実機の設定はまだ何も変えていない。
道具は ~/ros_ws/scratchpad/realcar_run/。走行前に係留を確かめること。経路を変えたら、実績のある低速で 1 本走ってから上げる。後退はさせない。

## 0. 判定の基準 (sim の結論)
- 近道 scg_r085 を通れるかどうかは、舵が本当に増えたか (指令 0.95 → 曲率 左 1.64・右 1.55 1/m の仮定) で決まる。
  舵角が増えていない場合 (m05dcj_weak) は 16 本中 0 本成功。北の壁 (7.0, 4.0) で毎回救済が要る。
- 合格の線: ③ で求める指令 ±0.85 以上の曲率が 左右とも 1.45 以上。

## ① 舵の端 (前輪を浮かせる、確認なしで実行してよい)
    python3 ~/ros_ws/tools/calib/steer_calib.py pwm
- 今の端は hw_params steer_left_us 1900 / steer_right_us 1100、上限は steer_limit_norm 0.75 (1800/1200 us)。
- 0.95 にあたる 1880 / 1120 us で、サーボがうならず、ロッドやダブルカルダンが当たらないかを見る。当たるなら、当たらない値 (例 0.90) を上限にする。

## ② 設定の差分 (① で OK のときに当てる。現在は未適用)
- src/minicar_hw/config/hw_params.yaml: steer_limit_norm 0.75 → 0.95 (① の結果)
- src/minicar_planning/config/vehicle_m05real.yaml mppi_controller: max_steer_rad 0.3125 → 0.396 (= 0.95 / 2.4、上限を変えたら組で変える)
- 補償 (sim の推奨。tune.py でも入れられる): mppi_controller.delay_comp_s=0.15・w_head=20.0・steer_realization=0.75
- 変えたら colcon build してから arm.sh で起動し直す

## ③ 外周 outer_w_hoio で舵の表を取り直す (この経路は実機ではまだ走っていない)
- 1 本目: ROUTE=outer_w_hoio。実績のある低速で 1 周する
- 2 本目以降: 直線 3.0・ay 4.5 で 3 周を録画する (sim K: 3 周 47.7 s・救済 0)
  sim の録画では、外周 3 周で |舵| > 0.85 が 142 点 (うち右は 46 点) と少ないので、3 周走らないと表が取れない
- 解析 (車を止めてから、録画は閉じた bag で):
    python3 scan_truth.py <bag> --out truth_1016.npz
    python3 ident_truth.py truth_1016.npz --out ident_truth_2026-10-16.json
  steer_curve の ±0.85・±0.95 を ① の基準と比べる
- ★舵の中立 (ident_truth の「舵の中立: 指令 … で直進」): 10/12 は +0.063 (左へ指令しないと直進しない)。sim ではこのずれで
  北の直線・⑤の中を参照線より 0.1〜0.2 m 北 (西向きの右) に寄って走り、速い設定の接触の原因になっていた (10/16 limit1016)。
  ダブルカルダン後に測り直し、hw_params steer_center_us を 中立 × 400 us 動かす (+0.063 なら +25 us)。動かしたら外周 1 本で確かめる

## ④ 近道 scg_r085 (③ で合格したときだけ)
- 1 本目: v_max 1.5 で 1 周する (sim L: 1 周 20.3 s、16 本すべて救済 0)。開口は x 6.35〜7.35、北の壁 (7.0, 4.2) を見ておく
- 次: 控えめな設定 (直線 3.0・ay 4.5、sim J: 3 周 37.9 s)
- 速い設定 (sim A: 直線 4.0・ay 5.5・減速 3.0・⑤上限 3.0 で 3 周 31.9 s) は、J を通してから別の日に
