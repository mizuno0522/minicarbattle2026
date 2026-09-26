# 構成 D′ (今の車両の推奨、sim 2026-09-27) — 適用手順

未適用。採用するなら以下を yaml に入れ、参照線を差し替える (コードの既定は従来どおりなので yaml だけで切り替わる)。

```yaml
# minicar_control/config/control.yaml  (cmd_arbiter)
max_throttle: 1.0                     # 0.85 → 1.0
speed_i_reset_on_brake: true          # 新設 (D′)。1 周目のヘアピンで止まりきれない崩れを塞ぐ (約 0.1 s 遅い)
# minicar_planning/config/planning.yaml
local_planner:  decel: 6.0            # 2.5 → 6.0
mppi_controller:
  decel: 6.0                          # 2.5 → 6.0
  speed_lead_s: 0.35                  # 新設
  use_route_speed_cap: true           # 新設
route_guide:
  speed_zones: '9.0,4.4,10.0,5.5,1.7' # 新設: ④の北西の角を 1.7 m/s
# minicar_fusion/config/fusion.yaml  (sensor_fusion)
health_age_grace_s: 0.10              # 新設
# minicar_sim/config/sim.yaml  (vehicle_sim, sim の忠実度の直し。実車には無関係)
brake_slip_underspeed: true
```

参照線: `route.yaml` を `tools/sweep/sub8_lines/route_loc_hp1.yaml` に (最初のヘアピン〜坂道の手前だけ引き直し。outer は元のまま)。
⚠ route.yaml の正本は `make_route_driven.sh` の生成物。採用するなら生成手順に 5 段目として race_line.py の呼び出しを足すこと:
`python3 tools/race_line.py --method nl --band 1.4 --margin 0.40 --w-len 1 --w-wall 200 --w-kcap 20 --keep 0 3.2 10.4 6.2 --keep 0 0 6.8 3.2 --keep 9.6 0 10.4 3.2 --keep 6.8 0 9.6 1.0`

一括で試すには:
`python3 tools/sweep/sub8.py X try_D qualify_nocam 3 control:cmd_arbiter.max_throttle=1.0 planning:local_planner.decel=6.0 planning:mppi_controller.decel=6.0 planning:mppi_controller.speed_lead_s=0.35 fusion:sensor_fusion.health_age_grace_s=0.10 sim:vehicle_sim.brake_slip_underspeed=true route:file=tools/sweep/sub8_lines/route_loc_hp1.yaml planning:mppi_controller.use_route_speed_cap=true "planning:route_guide.speed_zones='9.0,4.4,10.0,5.5,1.7'" control:cmd_arbiter.speed_i_reset_on_brake=true`

**実車へは直接入れないこと。** decel 6 と ay 7.2 は sim の μ0.85 前提。10/10 の初走行は memory の方針どおり ay_limit 4.0・舵の実現率の計測から。
