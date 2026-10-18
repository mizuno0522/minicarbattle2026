// =====================================================================
//  M-05 後輪エンコーダ（M5Stack ホールセンサユニット版）— ユニットの台（クリップ）
//  単位: mm。座標は m05_m5hall_drum.scad と同じ: 車軸 = Z（+Z がホイール側）、
//  上 = +Y、前 = +X、ホイールの内側の縁の端面が z = 0。
//
//  アップライト上面の「滑り台」（全幅 7・手すりの厚み 2・溝の内幅 3・高さ 5。
//  ホイール側が低く、車体側へ上る）に上からかぶせる。両側の壁で手すりの外側を、
//  真ん中の舌で溝を挟む。その上の水平な台に M5Stack のホールセンサユニット
//  （32 × 24 × 8、U084）を「表（センサ面）を下」にして寝かせ、LEGO 穴 2 つに
//  M3 ネジを通して留める。ユニットのケーブルと反対の端がドラムの真上に張り出す。
//  抜け止めは結束バンド（台の左右の穴 → アップライトの胴の下を一周）。
//
//  ★ = 実車で測る／当てて合わせる。mirror_part = true で右輪用。
//  台の上面（ユニットが載る面）を下にして印刷する。
// =====================================================================
mirror_part = false;

// ---------- M5Stack ホールセンサユニット（公式の構造データから） ----------
U_W = 24.0;  U_L = 32.0;  U_T = 8.0;     // 幅・長さ・厚さ
U_HOLE_D   = 4.8;                        // LEGO 穴（M3 が通る）
U_HOLE_X   = 8.0;                        // 穴の中心の左右（幅の中心から ±8 ＝ 16 mm 間隔）
U_HOLE_FROM_CONN = 12.0;                 // 穴の中心のケーブル側の端からの距離
SENSE_FROM_END   = 5.0;                  // ★ 素子の位置: ケーブルと反対の端からの距離（磁石で LED が点く所を測る）

// ---------- 置き場所 ----------
GAP     = 1.5;     // ドラムの磁石の外面とユニットの表のすき間
DRUM_R  = 27.0;    // m05_m5hall_drum.scad と同じ
Y_FACE  = DRUM_R + GAP;   // ユニットの表（下面）の高さ
U_END_Z = -1.0;    // ★ ユニットのホイール側の端（タイヤの内側の面 z = 0 から 1 mm 離す）

// ---------- 滑り台（★目測 10/18） ----------
SL_W     = 7.0;    // 全幅（前後方向）
SL_RAIL  = 2.0;    // 手すりの厚み
SL_GROOVE= 3.0;    // 溝の内幅
SL_H     = 5.0;    // 手すりの高さ（溝の深さ）
SL_ANG   = 30;     // ★ 傾き [°]（ホイール側が低い）。写真から見積もった仮の値
SL_TOP_Y = 25.0;   // ★ 滑り台の上端の高さ（車軸の中心から）。10/18 の「上の面まで 25」
SL_TOP_Z = -18.0;  // ★ その点の Z（ホイールの縁の端面から）
UPPER_ARM_CLEAR = 20.0;  // ★ 滑り台の上端から上のアームまで
UP_FACE_Z = -10.0;       // ★ アップライトのホイール側の面（縁の端面から 10、10/18 目測）。滑り台の下端

// ---------- 台・クリップ ----------
PLATE_T = 2.5;
FIT     = 0.2;     // クリップと滑り台のすき間（片側）
WALL    = 1.6;     // 手すりの外側の壁
CLIP_L  = 8.0;     // 滑り台に沿ってかぶせる長さ（滑り台の長さ 9.2 より短く）
SCREW_D = 2.8;     // M3 のタップ下穴（直接ねじ込む）。ナットを使うなら 3.3
TIE     = [3.4, 1.6];

$fn = 64;

// ---------- 導出 ----------
z_conn  = U_END_Z - U_L;                     // ユニットのケーブル側の端
z_sense = U_END_Z - SENSE_FROM_END;          // 素子の真下 ＝ ドラムの磁石の Z（MAG_Z に書き写す）
z_holes = z_conn + U_HOLE_FROM_CONN;
y_plate_bot = Y_FACE - PLATE_T;
// 台はユニットのケーブル側（素子から離れた側）の下だけに置く。素子の下は空ける
z_plate0 = z_conn - 1;
z_plate1 = z_sense - 7;

assert(y_plate_bot > SL_TOP_Y + 0.5, "台が滑り台に当たる（DRUM_R・GAP を見直す）");
assert(Y_FACE + U_T < SL_TOP_Y + UPPER_ARM_CLEAR - 2, "ユニットが上のアームに当たる");

echo(str("ユニットの表の高さ y = ", Y_FACE, "、上面 y = ", Y_FACE + U_T,
         "（上のアームまで ", SL_TOP_Y + UPPER_ARM_CLEAR - Y_FACE - U_T, " mm）"));
echo(str("素子の真下の Z = ", z_sense, " → m05_m5hall_drum.scad の MAG_Z に入れる"));

// 滑り台の座標系: 原点 = 上端（いちばん高い所）の点。ローカル +z = 滑り台に沿ってホイール側へ下る向き、
// ローカル −y = 滑り台の上面から下。断面は X（前後）。
module slide_frame() {
  translate([0, SL_TOP_Y, SL_TOP_Z]) rotate([SL_ANG, 0, 0]) children();
}
// 滑り台そのもの（手すり 2 本＋溝）を、上端から下へ h、長さ l だけ
module slide_body(o = 0, h = SL_H, l = 40) {
  slide_frame() translate([-SL_W / 2 - o, -h, -o]) cube([SL_W + 2 * o, h + o, l + o]);
}
module slide_groove(o = 0, h = SL_H, l = 40) {
  slide_frame() translate([-SL_GROOVE / 2 + o, -h, 0]) cube([SL_GROOVE - 2 * o, h + 1, l]);
}

module mount() {
  difference() {
    union() {
      // 台
      translate([-U_W / 2 - 2, y_plate_bot, z_plate0]) cube([U_W + 4, PLATE_T, z_plate1 - z_plate0]);
      // クリップ: 滑り台を包む外形と台をつなぐ
      hull() {
        slide_frame() translate([-SL_W / 2 - FIT - WALL, -SL_H, 0]) cube([SL_W + 2 * (FIT + WALL), SL_H + 0.01, CLIP_L]);
        translate([-SL_W / 2 - FIT - WALL, y_plate_bot, SL_TOP_Z - 1]) cube([SL_W + 2 * (FIT + WALL), 0.01, CLIP_L * cos(SL_ANG) + 1]);
      }
    }
    // 滑り台の外形（手すりの外側まで）を抜き、その上の空間も抜く
    slide_body(FIT, SL_H + 0.01, 60);
    // ユニットの LEGO 穴に合わせた M3 の下穴
    for (s = [-1, 1]) translate([s * U_HOLE_X, y_plate_bot - 1, z_holes]) rotate([-90, 0, 0]) cylinder(d = SCREW_D, h = PLATE_T + 2);
    // 結束バンドの穴（台の左右）
    // （クリップの左右、ネジ穴よりホイール側。アップライトの胴の下へ一周させる）
    for (s = [-1, 1]) translate([s * (SL_W / 2 + FIT + WALL + 1.0 + TIE[1] / 2) - TIE[1] / 2, y_plate_bot - 1, SL_TOP_Z + 1.0])
      cube([TIE[1], PLATE_T + 2, TIE[0]]);
  }
  // 溝に入る舌（手すりの間）
  intersection() {
    slide_groove(FIT, SL_H - 1, CLIP_L);
    translate([-10, 0, -80]) cube([20, y_plate_bot + 0.5, 160]);
  }
  // 舌と台をつなぐ（手すりの上の面より上だけ）
  difference() {
    hull() {
      slide_frame() translate([-SL_GROOVE / 2 + FIT, -0.01, 0]) cube([SL_GROOVE - 2 * FIT, 0.02, CLIP_L]);
      translate([-SL_GROOVE / 2 + FIT, y_plate_bot, SL_TOP_Z]) cube([SL_GROOVE - 2 * FIT, 0.01, CLIP_L * cos(SL_ANG)]);
    }
  }
}

module unit_preview() {
  color("dodgerblue", 0.85) difference() {
    translate([-U_W / 2, Y_FACE, z_conn]) cube([U_W, U_T, U_L]);
    for (s = [-1, 1]) translate([s * U_HOLE_X, Y_FACE - 1, z_holes]) rotate([-90, 0, 0]) cylinder(d = U_HOLE_D, h = U_T + 2);
  }
  // 素子の位置（仮）
  color("black") translate([0, Y_FACE - 0.01, z_sense]) rotate([-90, 0, 0]) cylinder(d = 3, h = 0.5);
}
SL_LEN = (UP_FACE_Z - SL_TOP_Z) / cos(SL_ANG);   // 滑り台の長さ（上端からアップライトの面まで）
module slide_preview() { color("dimgray") difference() { slide_body(0, SL_H, SL_LEN); slide_groove(0, SL_H - 0.01, SL_LEN + 1); } }

// 印刷向き: 台の上面（y = Y_FACE）を下に
mirror([mirror_part ? 1 : 0, 0, 0]) rotate([-90, 0, 0]) translate([0, -Y_FACE, 0]) mount();
