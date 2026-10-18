// =====================================================================
//  M-05 後輪エンコーダ（M5Stack ホールセンサユニット版）— 磁石ドラム
//  単位: mm。座標: 車軸 = Z（+Z がホイール側）、上 = +Y、前 = +X。
//  ホイールの内側（シャシ側）の縁の端面が z = 0。
//
//  ホイールの縁に差し込み（スピゴット）、つばを縁の端面に当てて接着する。
//  そこからシャシ側へ短い筒（ドラム）を伸ばし、外周に磁石 N_MAG 個を
//  「S 極を外向き」にそろえて埋める。真上に寝かせた M5Stack のユニット
//  （A3144E、S 極で反応）が、磁石の通過を 1 回転に N_MAG 回数える。
//
//  ★ = 実車で測ってから書き換える。左右同じ形を 2 個。つばを下にして印刷。
// =====================================================================

// ---------- ホイール（★実測） ----------
RIM_ID   = 44.0;   // ★ ホイール内側の縁の内径
RIM_LIP  = 1.8;    // ★ 縁から内側へ差し込める深さ
UPRIGHT_GAP = 10.0;  // ★ 縁の端面からアップライトのホイール側の面まで（10/18 目測）

// ---------- 磁石 ----------
N_MAG   = 6;       // 全部 S 極を外へ。ユニットの中の 3 個の素子の信号がつながらないよう少なめ
MAG_D   = 4.0;     // φ4 × 2 mm ネオジム（N52）。すき間 3.5 mm で約 50 mT（A3144E の動作は最大 35 mT）。φ3 × 1.5 では足りない見込み
MAG_T   = 2.0;
MAG_FIT = 0.2;

// ---------- ドラム ----------
DRUM_R    = 27.0;  // 外半径（＝ 磁石の外面）。ユニットの下面 Y_FACE − GAP（m05_m5hall_mount.scad）
DRUM_WALL = 3.0;   // 筒の厚さ（磁石の深さ 2 ＋ 1）
MAG_Z     = -6.0;  // ★ 磁石の中心の Z。m05_m5hall_mount.scad が echo する「素子の真下の Z」と同じにする
CLEAR     = 0.8;   // アップライトとのすき間
FLANGE_T  = 1.2;

$fn = 120;
DRUM_L = UPRIGHT_GAP - CLEAR;                 // 縁の端面からシャシ側への長さ
SPIGOT_D = RIM_ID - 0.2;

assert(-MAG_Z + MAG_D / 2 + 0.8 <= DRUM_L, "磁石がドラムからはみ出す（MAG_Z を浅く）");
assert(DRUM_R - DRUM_WALL > RIM_ID / 2 - 1.5, "ドラムが縁から離れすぎ（つばでつながらない）");

module drum() {
  difference() {
    union() {
      // スピゴット: 縁の内側へ +Z に RIM_LIP
      cylinder(d = SPIGOT_D, h = RIM_LIP);
      // つば ＋ 筒: z = 0 から −DRUM_L
      translate([0, 0, -FLANGE_T]) cylinder(r = DRUM_R, h = FLANGE_T);
      translate([0, 0, -DRUM_L]) cylinder(r = DRUM_R, h = DRUM_L);
    }
    // 中を抜く（アップライトの筒・車軸が通る）
    translate([0, 0, -DRUM_L - 1]) cylinder(r = DRUM_R - DRUM_WALL, h = DRUM_L + 1 - FLANGE_T);
    translate([0, 0, -FLANGE_T - 0.01]) cylinder(d = SPIGOT_D - 2 * 1.6, h = RIM_LIP + FLANGE_T + 1);
    // 磁石の穴（外周から半径方向に）
    for (i = [0 : N_MAG - 1]) rotate([0, 0, 90 + i * 360 / N_MAG])
      translate([DRUM_R - MAG_T, 0, MAG_Z]) rotate([0, 90, 0])
        cylinder(d = MAG_D + MAG_FIT, h = MAG_T + 1, $fn = 40);
  }
}

module magnets_preview() {
  for (i = [0 : N_MAG - 1]) rotate([0, 0, 90 + i * 360 / N_MAG])
    translate([DRUM_R - MAG_T, 0, MAG_Z]) rotate([0, 90, 0]) color("firebrick") cylinder(d = MAG_D, h = MAG_T, $fn = 40);
}

echo(str("ドラム: 外半径 ", DRUM_R, "、長さ ", DRUM_L, "、磁石 ", N_MAG, " 個 → 1 回転 ", N_MAG,
         " パルス（両エッジで ", 2 * N_MAG, " カウント）"));

// 印刷向き: スピゴットを上、筒の端を下に（z を反転してベッドへ）
translate([0, 0, DRUM_L]) drum();
