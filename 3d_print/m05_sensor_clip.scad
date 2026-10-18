// =====================================================================
//  M-05 後輪エンコーダ — センサブラケット「クリップ版」（ネジ穴を使わない）
//  単位: mm。座標は m05_magnet_ring.scad と同じ: 車軸 = Z（+Z がホイール側）、
//  前方 = +X、上 = +Y、リングの磁石面が z = 0、センサ面は z = -GAP。
//
//  アップライトの上の部分（前後の幅: 外側 7 / 内側 3、内外の厚み 2 の台形）に
//  上からかぶせて差し込み（深さ 5）、ホイール側の面に沿って板を下ろし、
//  磁石の円（PCD 36）の 12 時の位置でホール IC 2 個を磁石へ向ける。
//  抜け止めは結束バンド（クリップの上の溝 → アップライトの首の下を一周）。
//
//  ★ = ノギスなしの目測値。印刷して当て、合わなければ数字だけ直す。
//  mirror_bracket = true で右輪用。センサ面を下にして印刷（サポート不要）。
// =====================================================================
mirror_bracket = false;

// ---------- 磁石（m05_magnet_ring.scad と同じ値にする） ----------
N_MAG = 12;
PCD   = 36.0;

// ---------- センサ（ホール IC・SIP3 の "UA" 外形） ----------
IC_W = 4.2;  IC_H = 3.2;  IC_T = 1.6;
SENSOR_SPACING = 360 / N_MAG * 1.5;      // 45°（12 極）
GAP  = 1.5;                               // 磁石面とセンサ面のすき間
HEAD_T = 3.0;  HEAD_W = 8.0;  HEAD_ANG = 90;
LEAD_SLOT = [6.0, 3.6];

// ---------- アップライト（★目測） ----------
UP_W_OUT  = 7.0;    // ★ 上の部分の前後の幅（ホイール側）
UP_W_IN   = 3.0;    // ★ 同（シャシ側）
UP_T      = 2.0;    // ★ 内外の厚み
UP_DEPTH  = 5.0;    // ★ 上から差し込める深さ
UP_TOP_Y  = 25.0;   // ★ 車軸の中心からアップライトの上の面までの高さ
UP_FACE_Z = -6.5;   // ★ アップライトのホイール側の面の位置（磁石面から）。
                    //   ホイールの縁まで 10 mm の実測から逆算した仮の値。ここだけは当てて合わせる
ARM_CLEAR = 20.0;   // ★ 上のアームまでのすき間（チェックだけに使う）

// ---------- クリップ ----------
FIT     = 0.2;      // ポケットのすき間（片側）。きつければ 0.3、ゆるければ 0.1
WALL    = 1.6;      // ポケットの壁
TOP_T   = 2.0;      // ポケットの天井
TIE     = [3.4, 1.4];  // 結束バンド（幅 2.5 用）の溝: 幅・深さ

$fn = 96;

// ---------- 導出値 ----------
z_sensor_back = -GAP - HEAD_T;              // センサ板の裏（シャシ側の面）
z_pocket_out  = UP_FACE_Z + FIT;            // ポケットのホイール側の面
z_pocket_in   = UP_FACE_Z - UP_T - FIT;     // ポケットのシャシ側の面
y_pocket_bot  = UP_TOP_Y - UP_DEPTH;        // ポケットの下端（開口）
y_top         = UP_TOP_Y + TOP_T;           // クリップの上面
head_r1       = PCD / 2 + HEAD_W / 2;       // センサ板の外半径

assert(UP_FACE_Z < z_sensor_back, "アップライトの面がセンサ板に食い込む（UP_FACE_Z をもっと負に）");
assert(UP_W_OUT >= UP_W_IN, "台形の向き（外側が広い）を確認");
assert(y_top - UP_TOP_Y < ARM_CLEAR - 5, "上のアームとのすき間が 5 mm を切る");

function sensor_angles() = [HEAD_ANG - SENSOR_SPACING / 2, HEAD_ANG + SENSOR_SPACING / 2];

module head_2d() {
  span = SENSOR_SPACING + 2 * (IC_W / 2 + 3) / (PCD / 2) * 180 / PI;
  r0 = PCD / 2 - HEAD_W / 2;  r1 = head_r1;
  a0 = HEAD_ANG - span / 2;   a1 = HEAD_ANG + span / 2;
  polygon(concat(
    [for (a = [a0 : (a1 - a0) / 24 : a1 + 0.001]) r1 * [cos(a), sin(a)]],
    [for (a = [a1 : -(a1 - a0) / 24 : a0 - 0.001]) r0 * [cos(a), sin(a)]]));
}

// アップライトの上の部分の断面（XZ 平面の台形）。o = 片側の膨らみ
module upright_xz(o = 0) {
  polygon([[-UP_W_OUT / 2 - o, UP_FACE_Z + o], [UP_W_OUT / 2 + o, UP_FACE_Z + o],
           [ UP_W_IN / 2 + o, UP_FACE_Z - UP_T - o], [-UP_W_IN / 2 - o, UP_FACE_Z - UP_T - o]]);
}
// XZ の 2D を Y 方向 [y0, y1] に押し出す
module along_y(y0, y1) {
  translate([0, y1, 0]) rotate([90, 0, 0]) linear_extrude(y1 - y0) children();   // 2D の y → Z、押し出し → −Y
}

module bracket() {
  difference() {
    union() {
      // 1) センサ板（m05_sensor_bracket.scad と同じ弧）
      translate([0, 0, z_sensor_back]) linear_extrude(HEAD_T) head_2d();
      // 2) 縦の板: センサ板の中ほどからクリップの上面まで。アップライトの面〜センサ板の裏
      //    （センサ板と 0.5 mm 重ねて一体にする。磁石の円より外はセンサ面まで出さない＝リムを避ける）
      translate([-UP_W_OUT / 2 - WALL, PCD / 2, z_pocket_out])
        cube([UP_W_OUT + 2 * WALL, y_top - PCD / 2, z_sensor_back - z_pocket_out + 0.5]);
      // 3) クリップ: 台形のポケットを WALL で囲む
      along_y(y_pocket_bot, y_top) upright_xz(FIT + WALL);
    }
    // ポケット（下から差し込む）
    along_y(y_pocket_bot - 1, UP_TOP_Y) upright_xz(FIT);
    // センサのポケット＋リードの溝
    for (a = sensor_angles())
      translate((PCD / 2) * [cos(a), sin(a), 0]) rotate([0, 0, a]) {
        translate([-IC_H / 2, -IC_W / 2, -GAP - IC_T]) cube([IC_H, IC_W, IC_T + 0.01]);
        translate([-IC_H / 2 - LEAD_SLOT[0], -LEAD_SLOT[1] / 2, z_sensor_back - 0.01])
          cube([LEAD_SLOT[0], LEAD_SLOT[1], HEAD_T + 0.02]);
      }
    // 結束バンドの溝: クリップの上面を内外（Z）方向に横切る
    translate([-TIE[0] / 2, y_top - TIE[1], z_pocket_in - WALL - 1])
      cube([TIE[0], TIE[1] + 0.01, z_sensor_back - z_pocket_in + WALL + HEAD_T + 2]);
  }
}

module sensors_preview() {
  for (a = sensor_angles())
    translate((PCD / 2) * [cos(a), sin(a), 0]) rotate([0, 0, a])
      color("black") translate([-IC_H / 2, -IC_W / 2, -GAP - IC_T]) cube([IC_H, IC_W, IC_T]);
}

// 当てて確認する用: アップライトの上の部分（目測の形）
module upright_preview() {
  color("dimgray", 0.8) along_y(UP_TOP_Y - 14, UP_TOP_Y) upright_xz(0);
}

echo(str("クリップ上面 y = ", y_top, "（上のアームまで残り ", ARM_CLEAR - (y_top - UP_TOP_Y), " mm）",
         "、縦の板の厚さ = ", z_sensor_back - UP_FACE_Z, " mm"));

// 印刷向き: センサ面（z = -GAP）を下に。Y 軸まわりに 180° 回してベッドの上（z ≥ 0）へ。
// IC のポケットはベッド側に開き、クリップのポケットは横向きの台形の穴（斜面 45°）になる
mirror([mirror_bracket ? 1 : 0, 0, 0]) rotate([0, 180, 0]) translate([0, 0, GAP]) bracket();
