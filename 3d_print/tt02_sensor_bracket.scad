// =====================================================================
//  TT-02 プロペラシャフト・オドメトリ — センサブラケット（サドル）
//  単位: mm。座標: シャフトの軸 = Z、上 = +Y。シャフトの中心が原点。
//  カラー（tt02_shaft_collar.scad、外径 COLLAR_OD・長さ COLLAR_L・磁石 8 個）の真上に
//  弧の「サドル」をかぶせ、ホール IC 2 個をカラーの外周へ向けて（半径方向に）保持する。
//  サドルから横へ出したタブを、シャーシ中央のチャンネルの縁に M3 で留める。
//  ★の付いた値は実車で測ってから書き換える。
//
//  part = "bracket" : 印刷用（タブの裏を下に）
//  part = "check"   : カラー・磁石・IC との位置の確認（印刷しない）
// =====================================================================
part = "bracket";

// ---------- カラー（tt02_shaft_collar.scad と合わせる） ----------
COLLAR_OD = 22.0;
COLLAR_L  = 15.0;
N_MAG     = 8;          // N/S 交互 → 電気角 4 周期、1 周期 = 機械角 90°
MAG_D     = 3.0;

// ---------- センサ ----------
IC_W = 4.2;  IC_H = 3.2;  IC_T = 1.6;    // SIP3（UA）の幅・高さ・厚さ（★データシートで確認）
GAP  = 1.5;                               // カラー外周と IC のマーキング面のすき間
SENSOR_SPACING = 360 / N_MAG * 1.5;       // 67.5° ＝ 電気角 270°（−90° と同じ。符号は較正で合わせる）
SENSOR_CENTER  = 90;                      // 2 個の中央の角度（90° ＝ 真上）

// ---------- サドル ----------
SADDLE_T   = 4.0;       // 半径方向の厚さ
SADDLE_W   = 9.0;       // 軸方向の幅（カラー 15 の中央に載る）
SADDLE_PAD = 14;        // センサの外側に足す角度 [°]
LEAD_SLOT  = [3.6, 6.0];  // リードの溝（周方向の幅・軸方向の長さ）。チップ R・C を収める

// ---------- 取り付け（★シャーシ中央のチャンネルの縁） ----------
MOUNT_XY   = [24.0, 10.0];  // ★ M3 ネジの位置（シャフト中心から 横 +X・上 +Y）
MOUNT_T    = 3.0;            // タブの厚さ（軸方向に SADDLE_W と同じ幅で作る）
SCREW_D    = 3.2;
SLOT_L     = 4.0;            // 上下の長穴 → すき間（GAP）の合わせ
TIE_SLOT   = [3.2, 1.6];     // ケーブルの結束バンドの穴

$fn = 96;
R_IN  = COLLAR_OD / 2 + GAP + IC_T;   // サドルの内面（IC の裏面）
R_OUT = R_IN + SADDLE_T;

assert(SENSOR_SPACING + 2 * SADDLE_PAD < 180, "サドルが半周を超える");
assert(SADDLE_W <= COLLAR_L, "サドルがカラーより広い");

function sensor_angles() = [SENSOR_CENTER - SENSOR_SPACING / 2, SENSOR_CENTER + SENSOR_SPACING / 2];

module arc2d(r0, r1, a0, a1) {
  polygon(concat([for (a = [a0 : (a1 - a0) / 32 : a1 + 0.001]) r1 * [cos(a), sin(a)]],
                 [for (a = [a1 : -(a1 - a0) / 32 : a0 - 0.001]) r0 * [cos(a), sin(a)]]));
}

module bracket() {
  a0 = SENSOR_CENTER - SENSOR_SPACING / 2 - SADDLE_PAD;
  a1 = SENSOR_CENTER + SENSOR_SPACING / 2 + SADDLE_PAD;
  difference() {
    union() {
      // サドル（IC の裏から外側へ SADDLE_T）。IC のぶんだけ内側へ張り出して IC を抱える
      translate([0, 0, -SADDLE_W / 2]) linear_extrude(SADDLE_W) arc2d(COLLAR_OD / 2 + GAP, R_OUT, a0, a1);
      // タブ: サドルの端からネジ座まで
      translate([0, 0, -SADDLE_W / 2]) linear_extrude(SADDLE_W) hull() {
        translate(R_OUT * [cos(a0), sin(a0)] - [0, 0]) circle(d = MOUNT_T * 2);
        translate(MOUNT_XY) circle(d = SCREW_D + 6);
      }
    }
    // IC のポケット: 内面から IC_T の深さ（マーキング面がすき間 GAP を隔ててカラーへ向く）
    for (a = sensor_angles()) rotate([0, 0, a]) {
      translate([COLLAR_OD / 2 + GAP - 0.01, -IC_W / 2, -IC_H / 2]) cube([IC_T + 0.01, IC_W, IC_H]);
      // リードの溝: ポケットの端（+Z 側）から軸方向に出し、サドルの外へ抜ける
      translate([COLLAR_OD / 2 + GAP - 0.01, -LEAD_SLOT[0] / 2, IC_H / 2 - 0.01])
        cube([SADDLE_T + IC_T + 1, LEAD_SLOT[0], LEAD_SLOT[1]]);
    }
    // カラーの逃げ（内面より内側は何も無い）
    translate([0, 0, -SADDLE_W]) cylinder(d = COLLAR_OD + 2 * GAP, h = 2 * SADDLE_W);
    // M3 の上下の長穴
    translate([MOUNT_XY[0], MOUNT_XY[1], -SADDLE_W]) hull() for (s = [-SLOT_L / 2, SLOT_L / 2])
      translate([0, s, 0]) cylinder(d = SCREW_D, h = 2 * SADDLE_W, $fn = 32);
    // 結束バンドの穴（タブの中ほど、ケーブルの抜け止め）
    m = (R_OUT * [cos(a0), sin(a0)] + MOUNT_XY) / 2;
    translate([m[0] - TIE_SLOT[1] / 2, m[1] - TIE_SLOT[0] / 2, -SADDLE_W]) cube([TIE_SLOT[1], TIE_SLOT[0], 2 * SADDLE_W]);
  }
}

module collar_preview() {
  color("lightgray", 0.7) difference() {
    translate([0, 0, -COLLAR_L / 2]) cylinder(d = COLLAR_OD, h = COLLAR_L);
    translate([0, 0, -COLLAR_L]) cylinder(d = 6, h = 2 * COLLAR_L);
  }
  for (i = [0 : N_MAG - 1]) rotate([0, 0, 22.5 + i * 360 / N_MAG])
    translate([COLLAR_OD / 2 - 1.5, 0, 0]) rotate([0, 90, 0])
      color(i % 2 == 0 ? "firebrick" : "steelblue") cylinder(d = MAG_D, h = 1.55);
}

if (part == "bracket") {
  // 印刷向き: 軸方向の端面を下に（サドルとタブが 1 枚の板になる。サポート不要）
  translate([0, 0, SADDLE_W / 2]) bracket();
} else {
  collar_preview();
  color("orange") bracket();
  for (a = sensor_angles()) rotate([0, 0, a])
    color("black") translate([COLLAR_OD / 2 + GAP, -IC_W / 2, -IC_H / 2]) cube([IC_T, IC_W, IC_H]);
  echo(str("センサ間隔 = ", SENSOR_SPACING, "°、IC の裏の半径 = ", R_IN, "、サドルの外半径 = ", R_OUT));
}
