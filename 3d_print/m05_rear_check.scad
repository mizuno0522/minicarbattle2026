// =====================================================================
//  M-05 後輪エンコーダ — 組み付けの確認（印刷しない）
//  磁石リング・磁石・センサブラケット・ホール IC を、実際の位置関係で重ねて表示する。
//  寸法を変えたら、m05_magnet_ring.scad と m05_sensor_bracket.scad の両方で値をそろえる
//  （N_MAG・PCD など）。use はモジュールだけを読み込み、それぞれのファイルの値で描く。
// =====================================================================
use <m05_magnet_ring.scad>
use <m05_sensor_bracket.scad>

color("lightgray", 0.6) ring();
magnets_preview();
color("orange") bracket();
sensors_preview();
