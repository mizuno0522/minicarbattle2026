# 走行軌跡の速度マップ (2026-10-30)

`trajdata.py <sim の v3.0 の tag> <sim の v2.0 の tag> <out.json>` で sim の 2 周目と実機 10/29 15:40 の軌跡・速さを取り出し、
`build_map.py <dir>` で `speedmap.html` を作る。コース図 `course_bg.svgfrag` は設計記録の 10/12 の速度マップから切り出したもの。
実機の速さは LiDAR の当て直しの位置を 0.2 s の中央値で均して微分したもの。3.0 m/s 超は位置が滑っている区間として灰色にする。
