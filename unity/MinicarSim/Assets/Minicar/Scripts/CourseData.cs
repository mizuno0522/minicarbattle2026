// course.json (jetson/ros_ws/src/minicar_sim/scripts/export_unity_course.py が生成) の型。
// 数値の定義元は course.py / sim.yaml。ここに数値を書かないこと。
using System;

namespace Minicar
{
    [Serializable]
    public class WallData
    {
        public float x0, y0, x1, y1;
        public string color;     // "red" / "white"
        public bool divider;     // ⑤狭い道の中央仕切り (予選では無い)
    }

    [Serializable]
    public class AreaData
    {
        public string name;      // MU_HIGH / MU_LOW / ROUGH / SLOPE / TUNNEL / LIGHT
        public float x0, y0, x1, y1;
    }

    [Serializable]
    public class SlotData
    {
        public string name, color;
        public float x0, y0, x1, y1;
    }

    [Serializable]
    public class ArrowSignData
    {
        public float x, post_y0, post_y1, board_w, board_h, board_z0, post_h, post_r;
    }

    [Serializable]
    public class LightData
    {
        public float x, y, z, bar_ew, bar_ns, bar_z, leg_r;
    }

    [Serializable]
    public class CameraData
    {
        public int width, height;
        public float fov_deg, mount_height_m, pitch_deg, crop_top_frac, rate_hz;
    }

    [Serializable]
    public class VizData
    {
        public float speed_color_max_mps;
        public int trail_max_points;
        public float trail_min_dist_m;
        public float legend_x, legend_y0, legend_y1;
    }

    [Serializable]
    public class CourseData
    {
        public WallData[] walls;
        public float wall_height_m, wall_thickness_m;
        /// <summary>板の下端の床からの高さ。規約 p.34: 板は床から 30 mm 浮かせ、上端 120 mm。
        /// 古い course.json (項目なし) は 0 として読まれる。</summary>
        public float wall_base_m;
        public AreaData[] areas;
        public SlotData[] parking_slots;
        public float parking_tape_m;
        public ArrowSignData arrow_sign;
        public LightData light;
        public float tunnel_height_m;
        public CameraData camera;
        public VizData viz;
        // コース中心線 (閉ループ, [x0, y0, x1, y1, ...])。ミニマップと周回・セクタ表示用
        public float[] centerline_shortcut, centerline_long;
    }
}
