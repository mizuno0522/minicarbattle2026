// =====================================================================
//  M-05 後輪エンコーダ — センサブラケット（ホール IC 2 個を磁石リングへ向ける）
//  単位: mm。座標: 車軸 = Z（m05_magnet_ring.scad と同じ）。リングの磁石面が z = 0。
//  センサ面は z = -GAP（シャシ側）。アップライトの既存ネジに共締めする。
//  ★の付いた値は実車で測ってから書き換える（既定値は仮）。
//  mirror_bracket = true で右輪用。センサ面を下にして印刷（サポート不要）。
// =====================================================================
mirror_bracket = false;   // true で反対側（右輪）用

// ---------- 磁石（m05_magnet_ring.scad と同じ値にする） ----------
N_MAG = 12;        // 偶数（N/S 交互）
PCD   = 36.0;      // 磁石の中心を並べる円の直径

// ---------- センサ（ホール IC・SIP3 の "UA" 外形） ----------
IC_W   = 4.2;  IC_H = 3.2;  IC_T = 1.6;   // 幅・高さ・厚さ（★データシートで確認）
SENSOR_SPACING = 360 / N_MAG * 1.5;       // 45°（12 極）。電気角 270° = −90° 相当
GAP    = 1.5;                              // 磁石面とセンサ面のすき間

// ---------- ブラケット（★アップライトの既存ネジに合わせる） ----------
HEAD_T     = 3.0;     // センサを抱える板の厚さ
HEAD_W     = 8.0;     // 半径方向の幅
HEAD_ANG   = 90;      // センサ 2 個の中央の角度（0° = 車両前方、90° = 上）
SCREW_XY   = [14.0, 0.0];  // ★ 既存ネジの位置（車軸中心から、前方 +X・上 +Y）
SCREW_D    = 3.2;     // M3 用。長穴で ±SLOT_L/2 動かせる
SLOT_L     = 3.0;
STANDOFF_H = 4.0;     // ★ ネジ座面からセンサ面の高さ（軸方向のずれ）。ワッシャで微調整
ARM_W      = 7.0;
LEAD_SLOT  = [6.0, 3.6];  // リードの溝（長さ・幅）。チップの抵抗とコンデンサをリードに直付けして溝の中に収める
TIE_SLOT   = [3.2, 1.6];  // ケーブルを留める結束バンドの穴（腕の途中）

$fn = 96;
assert(N_MAG % 2 == 0, "N_MAG は偶数（N/S 交互）");

// =====================================================================
// センサ 2 個の角度（中央 HEAD_ANG から ±SENSOR_SPACING/2）
function sensor_angles() = [HEAD_ANG - SENSOR_SPACING / 2, HEAD_ANG + SENSOR_SPACING / 2];

module head_2d() {
  // 磁石の円に沿った弧の板。センサ 2 個と左右に 3 mm の余裕
  span = SENSOR_SPACING + 2 * (IC_W / 2 + 3) / (PCD / 2) * 180 / PI;
  r0 = PCD / 2 - HEAD_W / 2;  r1 = PCD / 2 + HEAD_W / 2;
  a0 = HEAD_ANG - span / 2;   a1 = HEAD_ANG + span / 2;
  polygon(concat(
    [for (a = [a0 : (a1 - a0) / 24 : a1 + 0.001]) r1 * [cos(a), sin(a)]],
    [for (a = [a1 : -(a1 - a0) / 24 : a0 - 0.001]) r0 * [cos(a), sin(a)]]));
}

module bracket() {
  hc = PCD / 2 * [cos(HEAD_ANG), sin(HEAD_ANG)];   // 弧の中央
  difference() {
    union() {
      // センサの板: z = -GAP - HEAD_T 〜 -GAP（上面がセンサ面）
      translate([0, 0, -GAP - HEAD_T]) linear_extrude(HEAD_T) head_2d();
      // 腕: 弧の中央からネジ座まで、同じ板厚
      translate([0, 0, -GAP - HEAD_T]) linear_extrude(HEAD_T)
        hull() { translate(hc) circle(d = ARM_W); translate(SCREW_XY) circle(d = ARM_W + 2); }
      // スペーサー: ネジ座面まで軸方向に延ばす
      translate([SCREW_XY[0], SCREW_XY[1], -GAP - HEAD_T - STANDOFF_H])
        cylinder(d = ARM_W + 2, h = STANDOFF_H);
    }
    // センサのポケット（ブランド面を磁石へ向け、面一）＋ リードの逃げ（内側へ）
    for (a = sensor_angles())
      translate((PCD / 2) * [cos(a), sin(a), 0]) rotate([0, 0, a]) {
        translate([-IC_H / 2, -IC_W / 2, -GAP - IC_T]) cube([IC_H, IC_W, IC_T + 0.01]);
        translate([-IC_H / 2 - LEAD_SLOT[0], -LEAD_SLOT[1] / 2, -GAP - HEAD_T - 0.01]) cube([LEAD_SLOT[0], LEAD_SLOT[1], HEAD_T + 0.02]);
      }
    // ケーブルの結束バンドの穴: 腕の中ほど
    translate([(hc[0] + SCREW_XY[0]) / 2, (hc[1] + SCREW_XY[1]) / 2, -GAP - HEAD_T - 1])
      rotate([0, 0, atan2(SCREW_XY[1] - hc[1], SCREW_XY[0] - hc[0])])
        translate([-TIE_SLOT[1] / 2, -TIE_SLOT[0] / 2, 0]) cube([TIE_SLOT[1], TIE_SLOT[0], HEAD_T + 2]);
    // ネジの長穴（弧の中央へ向かう向き → 半径方向の位置合わせ）
    d = hc - SCREW_XY;  ang = atan2(d[1], d[0]);
    translate([SCREW_XY[0], SCREW_XY[1], -GAP - HEAD_T - STANDOFF_H - 1])
      rotate([0, 0, ang]) hull() for (s = [-SLOT_L / 2, SLOT_L / 2])
        translate([s, 0, 0]) cylinder(d = SCREW_D, h = STANDOFF_H + HEAD_T + 2, $fn = 32);
  }
}

module sensors_preview() {
  for (a = sensor_angles())
    translate((PCD / 2) * [cos(a), sin(a), 0]) rotate([0, 0, a])
      color("black") translate([-IC_H / 2, -IC_W / 2, -GAP - IC_T]) cube([IC_H, IC_W, IC_T]);
}

// 印刷向き: センサ面を下に（ポケットが下向きの開口になる）
translate([0, 0, HEAD_T]) mirror([mirror_bracket ? 1 : 0, 0, 0]) rotate([180, 0, 0]) translate([0, 0, GAP + HEAD_T]) bracket();
