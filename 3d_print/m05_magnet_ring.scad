// =====================================================================
//  M-05 後輪エンコーダ — 磁石リング（ホイールの内側の縁に差し込む）
//  単位: mm。座標: 車軸 = Z。磁石面が z = 0 で、シャシ側（-Z）を向く。
//  ★の付いた値は実車で測ってから書き換える（既定値は仮）。
//  左右とも同じ形。2 個印刷する（磁石面を下にして、サポート不要）。
//  センサブラケットは m05_sensor_bracket.scad、組み付けの確認は m05_rear_check.scad。
//
//  分解能: 磁石 N_MAG 個（N/S 交互）→ 電気角 N_MAG/2 周期 → 素子 2 個で 4 逓倍
//          = 2 × N_MAG カウント/回転（N_MAG = 12 なら 24 カウント、周長 0.180 m で 7.5 mm）
// =====================================================================

// ---------- ホイール（★実測） ----------
RIM_ID   = 44.0;   // ★ ホイール内側（シャシ側）の縁の内径
RIM_LIP  = 1.8;    // ★ 縁から内側へ入れられる深さ（スピゴットの高さ）
UPRIGHT_CLEAR_D = 30.0;  // ★ リング面の位置で、アップライトとアームが通る円の直径

// ---------- 磁石 ----------
N_MAG     = 12;    // 偶数（N/S 交互）
MAG_D     = 3.0;   // φ3 × 1.5 mm ネオジム
MAG_T     = 1.5;
MAG_FIT   = 0.2;   // 穴の径の余裕（入らなければ 0.3）
PCD       = 36.0;  // 磁石の中心を並べる円の直径

// ---------- リング ----------
FLANGE_W  = 1.5;   // 縁の端面に当たるつば
FLANGE_T  = 1.2;   // つばの厚さ（= 磁石面からホイールの縁までの距離）
BODY_T    = FLANGE_T + RIM_LIP;   // リングの全厚
SPIGOT_D  = RIM_ID - 0.2;          // 縁に差し込む部分（接着前提のすきま 0.1）
FLANGE_OD = RIM_ID + 2 * FLANGE_W;
WALL      = 0.8;   // 磁石穴の周りの最小肉厚
RING_ID   = max(UPRIGHT_CLEAR_D + 1.0, PCD - MAG_D - 2 * WALL - 1.0);

$fn = 96;

// ---------- 前提のチェック ----------
assert(N_MAG % 2 == 0, "N_MAG は偶数（N/S 交互）");
assert(PCD / 2 + (MAG_D + MAG_FIT) / 2 + WALL <= SPIGOT_D / 2,
       "磁石穴がスピゴットの外へはみ出す。PCD を小さくするか RIM_ID を確認");
assert(PCD / 2 - (MAG_D + MAG_FIT) / 2 - WALL >= RING_ID / 2 - 0.01,
       "磁石穴が内径にかかる。PCD を大きくするか UPRIGHT_CLEAR_D を確認");
assert(MAG_T + 0.1 < BODY_T - 0.6, "磁石穴の奥に 0.6 mm 以上の肉が残らない");

// =====================================================================
module ring() {
  difference() {
    union() {
      cylinder(d = FLANGE_OD, h = FLANGE_T);                 // つば
      cylinder(d = SPIGOT_D, h = BODY_T);                    // 縁に入る部分
    }
    translate([0, 0, -1]) cylinder(d = RING_ID, h = BODY_T + 2);
    // 磁石穴: 磁石面（z = 0、シャシ側）から掘る。面一で収まる深さ
    for (i = [0 : N_MAG - 1])
      rotate([0, 0, i * 360 / N_MAG])
        translate([PCD / 2, 0, -1]) cylinder(d = MAG_D + MAG_FIT, h = MAG_T + 0.1 + 1);
    // 極性の目印: 0 番（N を外へ向ける穴）の外側のつばに切り欠き
    translate([FLANGE_OD / 2, 0, -1]) cylinder(d = 1.6, h = FLANGE_T + 2, $fn = 24);
    // 接着剤の逃げ: スピゴットの外周に 3 本の溝
    for (a = [30, 150, 270])
      rotate([0, 0, a]) translate([SPIGOT_D / 2, 0, FLANGE_T + (RIM_LIP + 1) / 2]) cube([1.2, 2.0, RIM_LIP + 1], center = true);
  }
}

module magnets_preview() {
  for (i = [0 : N_MAG - 1])
    rotate([0, 0, i * 360 / N_MAG]) translate([PCD / 2, 0, 0])
      color(i % 2 == 0 ? "firebrick" : "steelblue") cylinder(d = MAG_D, h = MAG_T);
}

ring();   // 磁石面（z = 0）を下にして印刷
