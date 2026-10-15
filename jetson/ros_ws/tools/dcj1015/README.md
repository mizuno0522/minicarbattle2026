# ダブルカルダン・フルベアリング化のあとの舵の見直し (2026-10-15 夜、sim のみ)

- batch1.sh / batch2.sh: 仮定の車 (vehicle:=m05dcj / m05dcj_s0 / m05dcj90 / m05dcj_weak) × 近道 scg_r085・外周 outer_w_hoio の 3 周。結果は batch*.log
  (tools/sim_real1012 の run.sh を使う。パスは Jetson の ~/ros_ws/scratchpad/sim_real1012 のまま)
- steer_use.py <上限> <bag...>: 録画から舵の指令の 99% 点・上限への張り付きの割合と場所
- まとめは docs/next_steps_2026-10-12.md の「10/15 夜 ダブルカルダン」の節
- batch3.sh: 速さを上げた設定 (直線 4.0・減速 3.0・横加速度 4.5/5.5)
- batch4.sh / batch5.sh: ⑤〜L4 の北だけ速さの上限 (vehicle:=m05dcj_z20/25/30、d1 = zone_decel 1.0)
- batch6〜8.sh: L1 の直線の振れ (delay_comp_s・w_head・w_dsteer・steer_tau_s、組み合わせ、保守的な舵の表 m05dcj_s0_z30d1)
- zone_speed.py x0,y0,x1,y1 <bag...>: 箱の中の本当の速さ
- l1_weave.py <bag...>: L1 の通過ごとの y の最小・振れ幅
