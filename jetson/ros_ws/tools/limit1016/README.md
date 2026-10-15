# 近道 8 秒台の検証 (2026-10-16、sim のみ)

他チーム Team2 の 1 周 8.3〜8.8 秒を目安に、近道 scg_r085 で理論の下限と sim の限界を確かめた。報告は limit_report.html
(アーティファクト https://claude.ai/artifact/KVy4ytNta55NfVEWtn4YUD と同じ中身)、docs/next_steps_2026-10-12.md の「10/16 限界」の節。

- qss_routes.py: route.yaml の任意の線で準定常の周回時間 (tools/sweep/qss_lap.py の lap_time を使う)。`qss_routes.py scg_r085 4.0,5.5,2.8,3.0`
- vs_qss.py: sim の録画の本当の速度を、参照線の準定常の速度と 12 区間で比べる (どこで時間を失っているか)
- limit.sh / limit2.sh / limit3.sh / limit4.sh: 掃引 (S 横加速度・減速・直線、Z ⑤の上限 3.5、M 車の最高速 3.6、T 舵のトリム)。結果は limit.log (1 本 1 行)
  走らせ方は dcj1015/night/night.sh と同じ (sim_real1012/run.sh、坂の開口の実測位置と図面に無い壁を env で入れる)
- rl_scg_m0.{25,30}.yaml: tools/race_line.py を近道に当てた線 (不採用: 1 周 27.96 → 30.16 m で下限も悪化)
- 仮定の車 (sim のみ、既定・実機の設定は不変): vehicle_m05dcj_z35d1 (⑤上限 3.5)、vehicle_m05dcj_trim_z30d1 / _trimz35 (舵の中立のずれ +0.063 を
  steer_center_us で打ち消した想定。中心だけ移し、左右の端は ±1 のまま)
