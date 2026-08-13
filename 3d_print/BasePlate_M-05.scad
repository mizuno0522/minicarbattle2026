// ==========================================
// ベースプレート（相欠き2分割仕様）
// ==========================================

// 出力モード: "left" (左パーツ), "right" (右パーツ), "both" (全体確認)
render_part = "right"; 

$fn = 60;
plate_width  = 300; 
plate_height = 160; 
plate_thick  = 5;   
corner_r     = 15;  

hole_diam    = 6;   
left_margin  = 50;  
hole_pitch_x = 218; 
hole_pitch_y = 70;  

pillar_w     = 300; 
pillar_d     = 10;  
pillar_h     = 10;  

// 分割・相欠き設定
split_x      = 150; // 分割中心位置 (mm)
overlap      = 20;  // 重なり幅 (mm)
clearance    = 0.2; // 嵌合用クリアランス (mm)

// --- 全体モデル ---
module full_model() {
    union() {
        difference() {
            hull() {
                translate([corner_r, corner_r, 0]) cylinder(h = plate_thick, r = corner_r);
                translate([plate_width - corner_r, corner_r, 0]) cylinder(h = plate_thick, r = corner_r);
                translate([plate_width - corner_r, plate_height - corner_r, 0]) cylinder(h = plate_thick, r = corner_r);
                translate([corner_r, plate_height - corner_r, 0]) cylinder(h = plate_thick, r = corner_r);
            }
            
            hole_y1 = (plate_height - hole_pitch_y) / 2;
            hole_y2 = (plate_height + hole_pitch_y) / 2;
            hole_x1 = left_margin;
            hole_x2 = left_margin + hole_pitch_x;
            
            for (pos = [[hole_x1, hole_y1], [hole_x1, hole_y2], [hole_x2, hole_y1], [hole_x2, hole_y2]]) {
                translate([pos[0], pos[1], -1]) cylinder(h = plate_thick + 2, d = hole_diam);
            }
        }
        
        translate([0, plate_height / 2 - pillar_d / 2, plate_thick])
            cube([pillar_w, pillar_d, pillar_h]);
    }
}

// --- 分割処理 ---
if (render_part == "both") {
    full_model();
} else if (render_part == "left") {
    // 左パーツ（重なり部のアッパー側＋柱をカットして下側を残す）
    difference() {
        full_model();
        translate([split_x + overlap / 2, -10, -10]) 
            cube([plate_width, plate_height + 20, 50]);
        translate([split_x - overlap / 2, -10, plate_thick / 2 - clearance / 2]) 
            cube([overlap + 1, plate_height + 20, 50]);
    }
} else if (render_part == "right") {
    // 右パーツ（重なり部のロアー側をカットして上側を残す）
    difference() {
        full_model();
        translate([-plate_width, -10, -10]) 
            cube([plate_width + split_x - overlap / 2, plate_height + 20, 50]);
        translate([split_x - overlap / 2 - 1, -10, -5]) 
            cube([overlap + 1, plate_height + 20, plate_thick / 2 + clearance / 2 + 5]);
    }
}