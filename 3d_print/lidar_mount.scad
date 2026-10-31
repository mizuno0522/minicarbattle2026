// ==========================================
// LiDAR マウントプレート (3段クランク仕様 - 中央貫通カット版 / 下部半円形)
// 上下2分割版: 垂直プレート途中で相欠き継ぎ + M3ボルト x4 で締結
// ==========================================

$fn = 60;

// --- 基本共通設定 (単位: mm) ---
plate_thick  = 5;     // プレートの厚み (5mm)
plate_width  = 160;   // 共通の横幅 (16cm)

// --- 1. 上部プレート設定 ---
top_length   = 90;    // 縦方向の長さ (9cm)
hole_diam    = 6;     // 固定穴の直径 (6mm)
hole_pitch_x = 70;    // 横方向の穴ピッチ (7cm)
hole_y_pos   = 40;    // 縦方向の穴位置 (4cm)

// 中央スリット設定
center_slot_w = 10;   // スリットの幅 (1cm = 10mm)

// --- 2. 中間（垂直）プレート設定 ---
mid_length   = 60;    // 下方向に下げる長さ (6cm)

// 中央下部の角穴 (配線通し用など)
mid_hole_w   = 25;    // 穴の横幅 (2.5cm)
mid_hole_h   = 20;    // 穴の高さ (2.0cm、下部プレート上面から)

// --- 3. 下部LiDARマウントプレート設定 ---
lidar_length = 80;    // 縦方向の長さ (8cm)
                      // plate_width / 2 (=80) で正確な半円、それ以外は半楕円
semi_fn      = 120;   // 半円外周の分割数 (なめらかさ)

// 下部プレート縁の壁
wall_height  = 20;    // 壁の高さ (2cm、下部プレート上面から)
wall_thick   = 3;     // 壁の厚み (3mm)

// --- 4. 上部プレート外周の補強壁 ---
// 上部プレートの外周に沿ってリブ状の壁を立てる (上部パーツのみ)。
rim_height    = 10;     // 壁の高さ (1cm, 上部プレート面から)
rim_thick     = 3;      // 壁の厚み (3mm)
rim_dir       = "down"; // "down" = 下面側 (垂直プレートと同じ側) / "up" = 上面側
rim_slit      = true;   // true = 中央スリットの両縁にも壁を立てる (左右の半分をそれぞれ枠で囲う)

// --- 6. 垂直プレートの分割 (上部パーツ / 下部パーツ) ---
// 垂直プレートを高さ途中で分割し、相欠き継ぎ (厚みを半分ずつ重ねる) + ボルト締結。
//   上部パーツ側 = 後ろ半分 (y = 85〜87.5)
//   下部パーツ側 = 前半分   (y = 87.5〜90)
// 組み立て後の外形は分割前と同じ。
split_z        = -25;   // 継ぎ手中心の高さ (上部プレート下面 z=0 基準, mm)
lap_len        = 20;    // 重ね代 (上下方向, 2cm)
fit_gap        = 0.2;   // はめあいクリアランス (印刷公差, mm)

// 締結ボルト (Y方向に貫通)
bolt_diam      = 3.4;   // M3 用通し穴
bolt_x_list    = [20, 50, 110, 140];  // 穴の X 位置

// 表示パーツ選択:
//   "assembly"    = 組立状態 (色分け)
//   "upper" / "lower" = 単品 (組立時の座標のまま)
//   "upper_print" = 上部パーツ単品・印刷向き  ← STL 出力用
//   "lower_print" = 下部パーツ単品・印刷向き  ← STL 出力用
//   "print"       = 両パーツを1枚のベッドに並べた印刷配置
// コマンドラインからの STL 出力例:
//   openscad -D 'part="upper_print"' -o lidar_mount_upper.stl lidar_mount.scad
//   openscad -D 'part="lower_print"' -o lidar_mount_lower.stl lidar_mount.scad
part = "assembly";

// 派生値
lap_top  = split_z + lap_len / 2;     // 重ね部の上端 (-15)
lap_bot  = split_z - lap_len / 2;     // 重ね部の下端 (-35)
lap_t    = plate_thick / 2;           // 相欠きの片側厚み (2.5)
vp_back  = top_length - plate_thick;  // 垂直プレート後面 Y (=85)
vp_bot_z = -mid_length + plate_thick; // 垂直プレート下端 = 下部プレート上面 (-55)

// 角穴と重ね部が干渉しないことの確認
assert(lap_bot >= vp_bot_z + mid_hole_h,
       "重ね部が中間プレートの角穴と重なっています。split_z を上げるか lap_len を短くしてください");
assert(lap_top <= -1, "重ね部が上部プレートに近すぎます");
// 下向きの補強壁が継ぎ手の重ね部にかからないことの確認
assert(rim_dir != "down" || rim_height <= -lap_top,
       "下向きの補強壁が継ぎ手の重ね部まで届いています。rim_height を短くするか split_z を下げてください");


// --- 下部プレートの2D形状 (中心基準の楕円) ---
module lidar_ellipse_2d() {
    scale([1, lidar_length / (plate_width / 2)])
        circle(r = plate_width / 2, $fn = semi_fn);
}

// 手前半分 (y >= 0) だけを残すためのマスク
module front_half_mask_2d() {
    translate([-plate_width / 2 - 1, 0])
        square([plate_width + 2, lidar_length + 1]);
}


// --- 上部プレートの2D外形 (スリット込み) ---
module top_plate_outline_2d() {
    difference() {
        square([plate_width, top_length]);
        if (rim_slit)
            translate([(plate_width - center_slot_w) / 2, -1])
                square([center_slot_w, top_length + 2]);
    }
}

// --- 外周補強壁 (2D: 外形から内側 rim_thick 分の枠) ---
module top_rim_2d() {
    difference() {
        top_plate_outline_2d();
        offset(delta = -rim_thick) top_plate_outline_2d();
    }
}

// --- 外周補強壁 (3D) ---
module top_rim() {
    eps = 0.01;
    difference() {
        if (rim_dir == "down")
            translate([0, 0, -rim_height])
                linear_extrude(height = rim_height + eps) top_rim_2d();
        else
            translate([0, 0, plate_thick - eps])
                linear_extrude(height = rim_height + eps) top_rim_2d();

        // スリットは常に貫通させておく (rim_slit = false でも壁がスリットを塞がないように)
        translate([(plate_width - center_slot_w) / 2, -1, -rim_height - 1])
            cube([center_slot_w, top_length + 2, rim_height * 2 + plate_thick + 2]);
    }
}


// --- 締結ボルト穴 (Y方向貫通, 上下パーツ共通位置) ---
module bolt_holes() {
    for (x = bolt_x_list)
        translate([x, vp_back - 1, split_z])
            rotate([-90, 0, 0])
                cylinder(h = plate_thick + 2, d = bolt_diam);
}

// ==========================================
// 上部パーツ: 上部プレート + 外周補強壁 + 垂直プレート上側
// ==========================================
module upper_part() {
    difference() {
        union() {
            // 1. 上部プレート (Top Plate)
            difference() {
                cube([plate_width, top_length, plate_thick]);

                // 横方向(X軸)に左右2箇所の穴を配置
                hole_x1 = (plate_width - hole_pitch_x) / 2; // X = 45mm
                hole_x2 = (plate_width + hole_pitch_x) / 2; // X = 115mm

                for (x = [hole_x1, hole_x2]) {
                    translate([x, hole_y_pos, -1])
                        cylinder(h = plate_thick + 2, d = hole_diam);
                }

                // 中央縦スリット (端まで角型に全貫通切り取り)
                translate([(plate_width - center_slot_w) / 2, -1, -1])
                    cube([center_slot_w, top_length + 2, plate_thick + 2]);
            }

            // 2a. 垂直プレート上側 (全厚み部: 重ね部上端 〜 上部プレート上面)
            translate([0, vp_back, lap_top])
                cube([plate_width, plate_thick, plate_thick - lap_top]);

            // 2b. 相欠き 後ろ半分 (重ね部)
            translate([0, vp_back, lap_bot + fit_gap])
                cube([plate_width, lap_t - fit_gap / 2, lap_top - lap_bot - fit_gap + 0.01]);

            // 4. 上部プレート外周の補強壁
            top_rim();
        }
        bolt_holes();
    }
}


// ==========================================
// 下部パーツ: 下部LiDARプレート + 垂直プレート下側
// ==========================================
module lower_part() {
    difference() {
        union() {
            // 2c. 垂直プレート下側 (全厚み部: 下部プレート上面 〜 重ね部下端)
            difference() {
                translate([0, vp_back, vp_bot_z - 0.01])
                    cube([plate_width, plate_thick, lap_bot - vp_bot_z + 0.01]);

                // 中央下部の角穴 (下部プレート上面から立ち上がる位置)
                translate([(plate_width - mid_hole_w) / 2, vp_back - 1, vp_bot_z - 1])
                    cube([mid_hole_w, plate_thick + 2, mid_hole_h + 1]);
            }

            // 2d. 相欠き 前半分 (重ね部)
            translate([0, vp_back + lap_t + fit_gap / 2, lap_bot - 0.01])
                cube([plate_width, lap_t - fit_gap / 2, lap_top - lap_bot - fit_gap + 0.01]);

            // 3. 下部LiDARマウントプレート (半円形 + 縁の壁)
            translate([plate_width / 2, vp_back, -mid_length]) {
                // 床板
                linear_extrude(height = plate_thick)
                    intersection() {
                        lidar_ellipse_2d();
                        front_half_mask_2d();
                    }

                // 曲線の縁に沿った壁 (直線側は垂直プレートなので壁なし)
                translate([0, 0, plate_thick])
                    linear_extrude(height = wall_height)
                        intersection() {
                            difference() {
                                lidar_ellipse_2d();
                                offset(delta = -wall_thick) lidar_ellipse_2d();
                            }
                            front_half_mask_2d();
                        }
            }
        }
        bolt_holes();
    }
}


// ==========================================
// 印刷向き配置 (原点 = ベッド左手前, Z=0 がベッド面)
// ==========================================
// 上部パーツ: 上下反転し、上部プレート上面をベッドに置く
// (下向きの補強壁と垂直プレートが上を向くのでサポート不要)
module upper_print() {
    if (rim_dir == "up")
        echo("WARNING: rim_dir=\"up\" では反転配置すると補強壁がベッド側になります。スライサーでの向き調整かサポートを検討してください");
    z_top = (rim_dir == "up") ? plate_thick + rim_height : plate_thick;
    translate([0, top_length, z_top])
        rotate([180, 0, 0])
            upper_part();
}

// 下部パーツ: 床板をそのままベッドに置く
module lower_print() {
    translate([0, -vp_back, mid_length])
        lower_part();
}


// ==========================================
// 描画
// ==========================================
if (part == "assembly") {
    color("SteelBlue")  upper_part();
    color("Orange")     lower_part();
} else if (part == "upper") {
    upper_part();
} else if (part == "lower") {
    lower_part();
} else if (part == "upper_print") {
    upper_print();
} else if (part == "lower_print") {
    lower_print();
} else if (part == "print") {
    upper_print();
    // 下部パーツは上部パーツと重ならないよう Y 方向にずらして並べる
    translate([0, top_length + 10, 0])
        lower_print();
}
