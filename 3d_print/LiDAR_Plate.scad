// ==========================================
// LiDAR マウントプレート (3段クランク仕様 - 中央貫通カット版)
// ==========================================

$fn = 60;

// --- 基本共通設定 (単位: mm) ---
plate_thick  = 5;     // プレートの厚み (5mm)
plate_width  = 160;   // 共通の横幅 (16cm)

// --- 1. 上部プレート設定 ---
top_length   = 80;    // 縦方向の長さ (8cm)
hole_diam    = 6;     // 固定穴の直径 (6mm)
hole_pitch_x = 70;    // 横方向の穴ピッチ (7cm)
hole_y_pos   = 40;    // 縦方向の穴位置 (4cm)

// 中央スリット設定
center_slot_w = 10;   // スリットの幅 (1cm = 10mm)

// --- 2. 中間（垂直）プレート設定 ---
mid_length   = 50;    // 下方向に下げる長さ (5cm)

// --- 3. 下部LiDARマウントプレート設定 ---
lidar_length = 80;    // 縦方向の長さ (8cm)
corner_r     = 15;    // 先端の角丸み半径 (15mm)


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
        translate([0, top_length - plate_thick, -mid_length + plate_thick])
            cube([plate_width, plate_thick, mid_length]);
            
        // 3. 下部LiDARマウントプレート (Bottom Plate)
        translate([0, top_length - plate_thick, -mid_length])
            hull() {
                // 付け根側
                cube([plate_width, 1, plate_thick]);
                
                // 先端側の左右2箇所を丸める
                translate([corner_r, lidar_length - corner_r, 0])
                    cylinder(h = plate_thick, r = corner_r);
                translate([plate_width - corner_r, lidar_length - corner_r, 0])
                    cylinder(h = plate_thick, r = corner_r);
            }
    }
}

// 描画実行
lidar_mount();