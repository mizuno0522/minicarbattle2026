// ==========================================
// M-05 搭載レイアウトの確認用 (印刷しない)
//  x = 前後 (x=300 が前)、y = 左右 (y=160 が左)、z = 上
//  ベースプレート上面 z=5。部品は外形の箱で表す
// ==========================================
use <BasePlate_M-05.scad>

$fn = 40;

// --- 1 段目: バッテリー 2 個を寝かせて左右に (SARDFXUL は幅 90 でリブをまたぐ。案ではリブを x66〜228 で外す想定だが、プレートは元のまま) ---

// SARDFXUL (18650×6, 12V)  125×90×30  → 右側
sard = [125, 90, 30];  sard_pos = [102, 1, 5];
// OEC-LPB20017-BK (Jetson用)  151×65×24.7 → 左側
oec  = [151, 65, 24.7]; oec_pos = [76, 94, 5];
// 29V 昇圧 DC-DC (寸法は仮)。SARDFXUL の後ろ
dcdc = [30, 60, 20];   dcdc_pos = [67, 15, 5];

// --- 2 段目: Jetson と Nano+ブレッドボード ---
deck_z     = 5 + 30 + 6;        // 下の電池 (最大 30mm) + 隙間 6mm
deck_thick = 3;
deck       = [250, 150];  deck_pos = [30, 5];
spacers    = [[50, 45], [50, 115], [268, 45], [268, 115]];  // 既存の 4 穴 (前 2 本は LiDAR プレートと共締め)

jetson = [100, 79, 30];  jetson_pos = [150, 80 - 79/2, deck_z + deck_thick + 5];  // 5mm スタンドオフ
bb     = [82, 55, 25];   bb_pos     = [55, 80 - 55/2, deck_z + deck_thick];       // ブレッドボード+Nano

// ---------- 描画 ----------
color("lightgray") full_model();
// ボディポスト (後ろ 2 本) の逃げ
color("red", 0.6) for (p = [[50, 45], [50, 115]]) translate([p[0], p[1], 5]) cylinder(h = deck_z - 5, d = 8);
// LiDAR プレートが乗る範囲 (x=228〜308)
color("orange", 0.5) translate([228, 0, 5]) cube([80, 160, 5]);

color("steelblue")  translate(sard_pos) cube(sard);
color("dimgray")    translate(oec_pos)  cube(oec);
color("gold")       translate(dcdc_pos) cube(dcdc);

color("silver") for (p = spacers) translate([p[0], p[1], 5]) cylinder(h = deck_z - 5, d = 6);
color("white", 0.4) translate([deck_pos[0], deck_pos[1], deck_z]) cube([deck[0], deck[1], deck_thick]);
color("green")  translate(jetson_pos) cube(jetson);
color("purple") translate(bb_pos)     cube(bb);
