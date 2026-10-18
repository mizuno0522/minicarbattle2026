// M-05 後輪エンコーダ（M5Stack ホールセンサユニット版）— 組み付けの確認（印刷しない）
// ドラム・磁石・台・ユニット・滑り台（目測の形）を車軸の座標で重ねる
use <m05_m5hall_drum.scad>
use <m05_m5hall_mount.scad>

color("lightgray", 0.7) drum();
magnets_preview();
color("orange") mount();
unit_preview();
slide_preview();
