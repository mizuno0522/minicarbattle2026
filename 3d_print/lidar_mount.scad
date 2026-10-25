// ==========================================
// LiDAR マウントプレート (3段クランク仕様 - 中央貫通カット版 / 下部半円形)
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
mid_length   = 50;    // 下方向に下げる長さ (5cm)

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


// --- マウントプレート本体 ---
module lidar_mount() {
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

        // 2. 中間プレート (Vertical Downward Plate)
        difference() {
            translate([0, top_length - plate_thick, -mid_length + plate_thick])
                cube([plate_width, plate_thick, mid_length]);

            // 中央下部の角穴 (下部プレート上面から立ち上がる位置)
            translate([(plate_width - mid_hole_w) / 2,
                       top_length - plate_thick - 1,
                       -mid_length + plate_thick])
                cube([mid_hole_w, plate_thick + 2, mid_hole_h]);
        }

        // 3. 下部LiDARマウントプレート (半円形 + 縁の壁)
        translate([plate_width / 2, top_length - plate_thick, -mid_length]) {
            // 床板
            linear_extrude(height = plate_thick)
                intersection() {
                    lidar_ellipse_2d();
                    front_half_mask_2d();
                }

            // 曲線の縁に沿った壁 (直線側は中間プレートなので壁なし)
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
}

// 描画実行
lidar_mount();
