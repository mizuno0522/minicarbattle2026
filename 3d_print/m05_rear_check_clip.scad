// M-05 後輪エンコーダ — クリップ版の組み付け確認（印刷しない）
// リング・磁石・クリップ・IC・アップライト（目測の形）を車軸の座標で重ねる
use <m05_magnet_ring.scad>
use <m05_sensor_clip.scad>

color("lightgray", 0.6) ring();
magnets_preview();
color("orange") bracket();
sensors_preview();
upright_preview();
