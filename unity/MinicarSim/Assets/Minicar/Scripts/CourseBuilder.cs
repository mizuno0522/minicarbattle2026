// course.json からコースの 3D を実行時に組み立てる。
// 形状の定義元は course.py。ここでは「どう見えるか」(材質・色) だけを決める。
using System.Collections.Generic;
using System.IO;
using UnityEngine;

namespace Minicar
{
    public partial class CourseBuilder : MonoBehaviour
    {
        public CourseData Data { get; private set; }
        public GameObject Divider { get; private set; }
        public Material ArrowFrontMaterial { get; private set; }
        public Light DisturbLight { get; private set; }
        public RealismData Realism { get; private set; }
        Light m_Ceiling;
        Material m_CarpetMat;
        Color m_CarpetBase = Color.white;
        readonly List<(Material mat, float dim)> m_TunnelFloor = new List<(Material, float)>();   // トンネルの中の床 (外の床の色に比をかける)
        Transform m_Tapes;

        Material m_Lit, m_Unlit;
        Transform m_Root;

        // vehicle_sim の合成カメラと同じ色 (BGR → RGB に並べ替え済み)
        static Color32 kCarpet = new Color32(92, 95, 95, 255);
        static Color32 kWallWhite = new Color32(226, 222, 212, 255);
        static Color32 kWallRed = new Color32(196, 38, 36, 255);
        static readonly Color32 kVelvet = new Color32(6, 6, 7, 255);
        static readonly Color32 kSus = new Color32(170, 172, 175, 255);
        static readonly Dictionary<string, Color32> kSlot = new Dictionary<string, Color32>
        {
            { "green", new Color32(70, 160, 70, 255) },
            { "red", new Color32(200, 60, 60, 255) },
            { "blue", new Color32(60, 90, 200, 255) },
        };

        public void Build()
        {
            string path = Path.Combine(Application.streamingAssetsPath, "course.json");
            Data = JsonUtility.FromJson<CourseData>(File.ReadAllText(path));
            m_Lit = Resources.Load<Material>("Mat_Lit");
            m_Unlit = Resources.Load<Material>("Mat_Unlit");
            m_Root = new GameObject("Course").transform;
            Realism = Data.realism ?? new RealismData();
            if (Realism.enable)
            {
                kCarpet = new Color32((byte)Realism.carpet_r, (byte)Realism.carpet_g, (byte)Realism.carpet_b, 255);
                kWallWhite = new Color32((byte)Realism.wall_white_r, (byte)Realism.wall_white_g, (byte)Realism.wall_white_b, 255);
                kWallRed = new Color32((byte)Realism.wall_red_r, (byte)Realism.wall_red_g, (byte)Realism.wall_red_b, 255);
            }

            // 会場は実際にコースを組んだ部屋 (CourseBuilder.Room.cs)。どの版・どの用途 (表示・検証) でも同じ
            BuildFloor();
            BuildRoom();
            BuildWalls();
            BuildWallFeet();
            RoomCushions();
            BuildAreas();
            BuildParking();
            BuildStartLines();
            BuildArrowSign();
            BuildLightRig();
            BuildVenueLighting();
            MarkOverhead();
        }

        // 真上からの全景 (RvizLayout) で床と走行軌跡を隠すものは別レイヤにする
        static readonly HashSet<string> kOverhead = new HashSet<string>
        {
            "TunnelBar", "TunnelPost", "TunnelFrame",
            "LightBarNS", "LightLeg", "StageLight", "ArrowTopBar", "ArrowHanger",
        };

        void MarkOverhead()
        {
            foreach (Transform t in m_Root)
                if (kOverhead.Contains(t.name)) t.gameObject.layer = RvizLayout.OverheadLayer;
        }

        // ------------------------------------------------------------------
        Material Lit(Color32 c, Texture2D tex = null, float smooth = 0.1f, Vector2? tiling = null)
        {
            var m = new Material(m_Lit) { color = c };
            if (tex != null)
            {
                m.mainTexture = tex;
                m.mainTextureScale = tiling ?? Vector2.one;
            }
            m.SetFloat("_Glossiness", smooth);
            m.SetFloat("_Metallic", 0f);
            return m;
        }

        // 粒状のノイズ (カーペット・芝・木目の「一様でない」見え)。
        // 検出器が一様色に頼らないように、OpenCV 側の斑点描画と同じ役割。
        static Texture2D Speckle(int size, float amp, int seed, bool streak = false)
        {
            var rng = new System.Random(seed);
            var t = new Texture2D(size, size, TextureFormat.RGB24, true) { wrapMode = TextureWrapMode.Repeat };
            var px = new Color32[size * size];
            for (int y = 0; y < size; y++)
            {
                float row = streak ? (float)(rng.NextDouble() - 0.5) * amp * 0.6f : 0f;
                for (int x = 0; x < size; x++)
                {
                    float v = 1f + (float)(rng.NextDouble() - 0.5) * amp + row;
                    byte b = (byte)Mathf.Clamp(v * 200f, 0, 255);
                    px[y * size + x] = new Color32(b, b, b, 255);
                }
            }
            t.SetPixels32(px);
            t.Apply(true);
            return t;
        }

        GameObject Box(string name, Vector3 center, Vector3 size, Quaternion rot, Material mat)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = name;
            Destroy(go.GetComponent<Collider>());
            go.transform.SetParent(m_Root, false);
            go.transform.SetPositionAndRotation(center, rot);
            go.transform.localScale = size;
            go.GetComponent<Renderer>().sharedMaterial = mat;
            return go;
        }

        // 床に貼る矩形 (ROS 座標の軸平行矩形)。z は重なり順のための浮かせ量。
        GameObject FloorRect(string name, float x0, float y0, float x1, float y1, float z, Material mat)
        {
            Vector3 c = RosFrame.ToUnity((x0 + x1) * 0.5f, (y0 + y1) * 0.5f, z);
            var size = new Vector3(Mathf.Abs(y1 - y0), 0.002f, Mathf.Abs(x1 - x0));
            return Box(name, c, size, Quaternion.identity, mat);
        }

        // 4 隅 (ROS 座標) の板。normal を向く面だけを表にする。
        public static Mesh QuadMesh(Vector3 tl, Vector3 tr, Vector3 br, Vector3 bl, Vector3 normal)
        {
            var m = new Mesh();
            m.vertices = new[] { tl, tr, br, bl };
            m.uv = new[] { new Vector2(0, 1), new Vector2(1, 1), new Vector2(1, 0), new Vector2(0, 0) };
            int[] tri = { 0, 1, 2, 0, 2, 3 };
            if (Vector3.Dot(Vector3.Cross(tr - tl, br - tl), normal) < 0f)
                tri = new[] { 0, 2, 1, 0, 3, 2 };
            m.triangles = tri;
            m.RecalculateNormals();
            m.RecalculateBounds();
            return m;
        }

        GameObject MeshObject(string name, Mesh mesh, Material mat)
        {
            var go = new GameObject(name);
            go.transform.SetParent(m_Root, false);
            go.AddComponent<MeshFilter>().sharedMesh = mesh;
            go.AddComponent<MeshRenderer>().sharedMaterial = mat;
            return go;
        }

        // ------------------------------------------------------------------
        void BuildFloor()
        {
            // パンチカーペット (コース内)。部屋の床 (コースの外) は BuildRoom
            m_CarpetMat = RoomCarpet(6.55f, 10.45f);
            m_CarpetBase = m_CarpetMat.color;
            FloorRect("Carpet", -0.05f, -0.1f, 10.4f, 6.45f, 0f, m_CarpetMat).GetComponent<Renderer>().shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        }

        void BuildWalls()
        {
            var d = Data;
            // 木の板を塗ったもの (規約: コース壁材…木材)。塗装のつやを出す
            var white = Lit(kWallWhite, Speckle(128, 0.08f, 3, true), 0.55f, new Vector2(1, 8));
            var red = Lit(kWallRed, Speckle(128, 0.08f, 4, true), 0.62f, new Vector2(1, 8));
            var velvet = Lit(kVelvet, null, 0.0f);
            AreaData tunnel = System.Array.Find(d.areas, a => a.name == "TUNNEL");
            // 暗幕の中の壁は天井光も環境光も届かないので、材質ごと暗くする
            // (ビルトイン RP の環境光は遮蔽されないため、影だけでは暗くならない)
            var whiteDark = Lit(Dim(kWallWhite, kTunnelDim), null, 0.1f);
            var redDark = Lit(Dim(kWallRed, kTunnelDim), null, 0.1f);

            for (int i = 0; i < d.walls.Length; i++)
            {
                var w = d.walls[i];
                Vector3 a = RosFrame.ToUnity(w.x0, w.y0, 0f), b = RosFrame.ToUnity(w.x1, w.y1, 0f);
                float len = Vector3.Distance(a, b);
                if (len < 1e-3f) continue;
                Quaternion rot = Quaternion.LookRotation((b - a) / len, Vector3.up);
                Vector3 mid = (a + b) * 0.5f;

                float mx = (w.x0 + w.x1) * 0.5f, my = (w.y0 + w.y1) * 0.5f;
                bool inTunnel = tunnel != null && Inside(tunnel, mx, my, 0f);
                // 板は床から wall_base_m (30 mm) 浮いている (規約 p.34)。上端 = base + height。
                float wallTop = d.wall_base_m + d.wall_height_m;
                var go = Box($"Wall{i:00}_{w.color}", mid + Vector3.up * (d.wall_base_m + d.wall_height_m * 0.5f),
                             new Vector3(d.wall_thickness_m, d.wall_height_m, len), rot,
                             inTunnel ? (w.color == "red" ? redDark : whiteDark) : (w.color == "red" ? red : white));
                if (w.divider) Divider = go;

                // 内周の暗幕 (区域の内側に完全に入っている壁 = 八角の内コーナー)
                bool innerWall = tunnel != null && Inside(tunnel, w.x0, w.y0, -0.05f) && Inside(tunnel, w.x1, w.y1, -0.05f);
                if (innerWall)
                    Box($"TunnelInnerSheet{i:00}", mid + Vector3.up * (wallTop + (d.tunnel_height_m - wallTop) * 0.5f),
                        new Vector3(0.004f, d.tunnel_height_m - wallTop, len), rot, velvet);
            }

            if (tunnel != null) BuildTunnel(tunnel, velvet);
        }

        const float kTunnelDim = 0.22f;          // 暗幕の中の板の見かけの明るさ (外に対する比)。板は幕の外なので中からは見えない
        // 中の床の明るさ (外の床に対する比): 入口から kTunnelDimNearM までは Near、kTunnelDimFarM より奥は Far、その間はなめらかに
        const float kTunnelDimNear = 0.87f, kTunnelDimFar = 0.65f, kTunnelDimNearM = 0.3f, kTunnelDimFarM = 1.5f, kTunnelFloorStep = 0.1f;

        static Color32 Dim(Color32 c, float k) =>
            new Color32((byte)(c.r * k), (byte)(c.g * k), (byte)(c.b * k), 255);

        // ①トンネルの暗幕の平面形 (規約 p.25 の上面図): 南・北の辺 195cm、東の角は 110cm の斜め、東の辺 105cm。
        // 西は出入口で開いている (幕なし)。上部は OPEN (p.21「上部はOPEN」)、高さ 133cm。
        const float kTunnelSide = 1.95f, kTunnelDiag = 1.10f, kTunnelEast = 1.05f;
        // 内側の幕 (p.25 上面図): 西の入口から 55cm、幅 13cm。L1/L2 仕切りを中心に包み、先端から 5cm 先で閉じる。入口の骨組みの棒 95cm (正面図)
        const float kTunnelInnerLen = 0.55f, kTunnelInnerW = 0.13f, kTunnelInnerY = 1.90f, kTunnelRafter = 0.95f;
        // 骨組みは幕の外側に約 3cm、途中の横棒は床から 0.475 m (図面に寸法がないので、Mac の会場の立体で写真から測った値)
        const float kTunnelFrameOut = 0.03f, kTunnelMidRail = 0.475f;

        /// 暗幕を板の内側に置く (p.25: 幕は板の内側に垂れ、裾は板の下からコースの外へ引っ張る。中は黒一色)。
        /// 幕の辺のすぐ外にある板が、厚みの半分を含めて幕の内側へ出る所では、その辺を板の内側の面より 5mm 内側まで寄せる
        /// (2026-12-28: 南東の斜めの板 (10.30,1.42)-(9.45,0.50) が幕の内側へ約 1.3cm 出て、中から赤く見えていた)。角は寄せた辺どうしの交点。
        /// 今の壁では南東の斜めの辺 17.3mm、東の辺 18.2mm
        Vector2[] InsetFromWalls(Vector2[] p)
        {
            if (Data.walls == null || p.Length < 3) return p;
            Vector2 c = Vector2.zero; foreach (var v in p) c += v; c /= p.Length;
            float half = Data.wall_thickness_m * 0.5f;
            int n = p.Length - 1;
            var off = new float[n]; var nrm = new Vector2[n];
            for (int i = 0; i < n; i++)
            {
                Vector2 a = p[i], u = (p[i + 1] - p[i]).normalized, nv = new Vector2(-u.y, u.x);
                if (Vector2.Dot(c - a, nv) < 0f) nv = -nv;                       // 内向き
                nrm[i] = nv;
                float len = Vector2.Distance(p[i], p[i + 1]);
                foreach (var w in Data.walls)
                {
                    // 板の中心線のうち、幕の辺の範囲 (0 < along < len) に入る部分の両端で、内側へ出る量を見る。
                    // 内側へ出る量は板に沿って一次式なので、最大は両端のどちらか (前は板ごとに 41 点を調べていて、
                    // 東の辺の寄せが 6.1mm と、正しい 18.2mm より足りなかった)
                    Vector2 w0 = new Vector2(w.x0, w.y0), w1 = new Vector2(w.x1, w.y1);
                    float a0 = Vector2.Dot(w0 - a, u), a1 = Vector2.Dot(w1 - a, u), lo = 0f, hi = 1f;
                    if (Mathf.Abs(a1 - a0) < 1e-6f) { if (a0 <= 0f || a0 >= len) continue; }
                    else
                    {
                        float t0 = (0f - a0) / (a1 - a0), t1 = (len - a0) / (a1 - a0);
                        lo = Mathf.Max(0f, Mathf.Min(t0, t1)); hi = Mathf.Min(1f, Mathf.Max(t0, t1));
                        if (lo >= hi) continue;
                    }
                    foreach (float t in new[] { lo, hi })
                    {
                        float inward = Vector2.Dot(Vector2.Lerp(w0, w1, t) - a, nv);
                        if (inward + half > -0.05f && inward < 0.30f)
                            off[i] = Mathf.Max(off[i], inward + half + 0.005f);
                    }
                }
            }
            var q = new Vector2[p.Length];
            q[0] = p[0] + nrm[0] * off[0];
            q[n] = p[n] + nrm[n - 1] * off[n - 1];
            for (int i = 1; i < n; i++)
            {
                Vector2 a1 = p[i - 1] + nrm[i - 1] * off[i - 1], d1 = p[i] - p[i - 1];
                Vector2 a2 = p[i] + nrm[i] * off[i], d2 = p[i + 1] - p[i];
                float den = d1.x * d2.y - d1.y * d2.x;
                q[i] = Mathf.Abs(den) < 1e-6f ? p[i] + nrm[i] * off[i]
                     : a1 + d1 * (((a2.x - a1.x) * d2.y - (a2.y - a1.y) * d2.x) / den);
            }
            return q;
        }

        void BuildTunnel(AreaData t, Material velvet)
        {
            float h = Data.tunnel_height_m, th = 0.006f;
            // 南西の角 (区域の西端・南端) から、南 → 南東の斜め → 東 → 北東の斜め → 北 の順に幕を張る
            float d = kTunnelDiag / Mathf.Sqrt(2f), x0 = t.x0, y0 = t.y0, xs = x0 + kTunnelSide;
            var pts = new[]
            {
                new Vector2(x0, y0), new Vector2(xs, y0), new Vector2(xs + d, y0 + d),
                new Vector2(xs + d, y0 + d + kTunnelEast), new Vector2(xs, y0 + 2f * d + kTunnelEast),
                new Vector2(x0, y0 + 2f * d + kTunnelEast),
            };
            pts = InsetFromWalls(pts);
            var sus = Lit(kSus, null, 0.7f);
            float r = 0.02f;
            // SUS の骨組み (柱・上の縁・途中の横棒) は幕の外側 (p.25 の外から撮った写真。中から見えるのは入口の柱と上の縁だけ)。
            // 幕の辺から外へ kTunnelFrameOut 出す。角の柱は、となりの 2 辺の外向きの平均の向きへ出す
            Vector2 cen = Vector2.zero; foreach (var v in pts) cen += v; cen /= pts.Length;
            var outN = new Vector2[pts.Length - 1];
            for (int i = 0; i + 1 < pts.Length; i++)
            {
                Vector2 u = (pts[i + 1] - pts[i]).normalized, nv = new Vector2(u.y, -u.x);
                outN[i] = Vector2.Dot(cen - pts[i], nv) > 0f ? -nv : nv;
            }
            Vector3 U(Vector2 p, float z) => RosFrame.ToUnity(p.x, p.y, z);
            for (int i = 0; i + 1 < pts.Length; i++)
            {
                Vector3 a = U(pts[i], 0f), b = U(pts[i + 1], 0f);
                float len = Vector3.Distance(a, b);
                Quaternion rot = Quaternion.LookRotation((b - a) / len, Vector3.up);
                Vector3 mid = (a + b) * 0.5f;
                // 暗幕は床まで (裾はコースの外へ引っ張って留める、p.25)
                Box($"Curtain{i}", mid + Vector3.up * (h * 0.5f), new Vector3(th, h, len), rot, velvet);
                Vector2 o = outN[i] * kTunnelFrameOut;
                Vector3 fm = U((pts[i] + pts[i + 1]) * 0.5f + o, 0f);
                Box("TunnelBar", fm + Vector3.up * h, new Vector3(r, r, len), rot, sus);                    // 上の縁
                Box("TunnelBar", fm + Vector3.up * kTunnelMidRail, new Vector3(r, r, len), rot, sus);       // 途中の横棒
            }
            for (int i = 0; i < pts.Length; i++)
            {
                Vector2 o = (i == 0 ? outN[0] : i == pts.Length - 1 ? outN[i - 1] : (outN[i - 1] + outN[i]).normalized) * kTunnelFrameOut;
                Box("TunnelPost", U(pts[i] + o, h * 0.5f), new Vector3(r, h, r), Quaternion.identity, sus);
            }

            // 内側の幕 (p.25 上面図の 55cm x 13cm と右下の写真): 西の入口から、L1/L2 仕切りの先を暗幕で包む。東の端は閉じる。高さは外側と同じ
            // 仕切りの先 (西からトンネルの中へ入る水平の壁の東の端) を包む。見つからなければ図面の値 (y 1.90、入口から 55cm)
            float iy = kTunnelInnerY, ix1 = x0 + kTunnelInnerLen, iw = kTunnelInnerW * 0.5f;
            if (Data.walls != null)
                foreach (var w in Data.walls)
                {
                    float ex = Mathf.Max(w.x0, w.x1), wx = Mathf.Min(w.x0, w.x1);
                    if (Mathf.Abs(w.y0 - w.y1) < 1e-3f && wx < x0 && ex > x0 && w.y0 > t.y0 && w.y0 < t.y1)
                    { iy = w.y0; ix1 = Mathf.Max(x0 + kTunnelInnerLen, ex + 0.05f); }
                }
            foreach (var (ya, yb, xa, xb) in new[] { (iy - iw, iy - iw, x0, ix1), (iy + iw, iy + iw, x0, ix1), (iy - iw, iy + iw, ix1, ix1) })
            {
                Vector3 a = RosFrame.ToUnity(xa, ya, 0f), b = RosFrame.ToUnity(xb, yb, 0f);
                float len = Vector3.Distance(a, b);
                Box("CurtainInner", (a + b) * 0.5f + Vector3.up * (h * 0.5f), new Vector3(th, h, len), Quaternion.LookRotation((b - a) / len, Vector3.up), velvet);
            }

            // 西の入口の骨組み (p.25 正面図と左上の写真): 95cm の棒 2 本ずつの山形が 2 つ。谷は外側の幕の上端の高さ。上に幕は無い
            float yS = pts[0].y, yN = pts[pts.Length - 1].y, half = (yN - yS) * 0.25f;
            float rise = Mathf.Sqrt(Mathf.Max(0f, kTunnelRafter * kTunnelRafter - half * half));
            for (int g = 0; g < 2; g++)
            {
                float ya = yS + g * 2f * half, yc = ya + half, yb = ya + 2f * half;
                foreach (var (y1, z1, y2, z2) in new[] { (ya, h, yc, h + rise), (yc, h + rise, yb, h) })
                {
                    Vector3 a = RosFrame.ToUnity(x0, y1, z1), b = RosFrame.ToUnity(x0, y2, z2);
                    float len = Vector3.Distance(a, b);
                    Box("TunnelFrame", (a + b) * 0.5f, new Vector3(r, r, len), Quaternion.LookRotation((b - a) / len, Vector3.up), sus);
                }
            }

            // 中の床 (暗いカーペット)。カーペットの上に重ねる
            // 中の床: 入口から奥へなだらかに暗くする (外の床に対する明るさの比)。実車のカメラの画像で、入ってすぐ 0.87・奥 0.65 だった
            // (JetRacer のカメラ、2026-10-18 の走行の 10 枚、1 枚の中で手前の外の床を 1 とした画面の値の比。Mac のセッションが測った)。
            // ✎ 2026-12-28 前は天井の暗幕がある前提の 0.22 で一定だった (上部 OPEN にしてからは暗すぎた)
            //   外の床と同じカーペットの材質 (模様・凹凸) に比をかける。前は色だけの別の材質 (kCarpet) で、比が外の見え方の比にならなかった
            float span = t.x1 - t.x0;
            int nStrip = Mathf.Max(1, Mathf.CeilToInt(span / kTunnelFloorStep));
            for (int k = 0; k < nStrip; k++)
            {
                float xa = t.x0 + span * k / nStrip, xb = t.x0 + span * (k + 1) / nStrip;
                float depth = (xa + xb) * 0.5f - t.x0;
                float dim = Mathf.Lerp(kTunnelDimNear, kTunnelDimFar, Mathf.InverseLerp(kTunnelDimNearM, kTunnelDimFarM, depth));
                Material m;
                if (m_CarpetMat != null)
                {
                    m = new Material(m_CarpetMat) { color = m_CarpetBase * dim };
                    m_TunnelFloor.Add((m, dim));
                    // 外の床 (x -0.05〜、y -0.1〜、0.8 m で模様 1 回) と模様の位置をそろえる。テクスチャの u は y、v は x
                    var scale = new Vector2((t.y1 - t.y0) / 0.8f, (xb - xa) / 0.8f);
                    var off = new Vector2(Mathf.Repeat((t.y0 + 0.1f) / 0.8f, 1f), Mathf.Repeat((xa + 0.05f) / 0.8f, 1f));
                    foreach (var tex in new[] { "_MainTex", "_BumpMap" })
                        if (m.HasProperty(tex)) { m.SetTextureScale(tex, scale); m.SetTextureOffset(tex, off); }
                }
                else m = Lit(Dim(kCarpet, dim), Speckle(256, 0.28f, 9), 0.0f, new Vector2(12f * (xb - xa) / span, 18));
                FloorRect("TunnelFloor", xa, t.y0, xb, t.y1, 0.0035f, m);
            }
        }

        static bool Inside(AreaData a, float x, float y, float margin) =>
            x >= a.x0 - margin && x <= a.x1 + margin && y >= a.y0 - margin && y <= a.y1 + margin;

        void BuildAreas()
        {
            // 重なり順: 芝の上に滑り板 (vehicle_sim の surface_at と同じ優先)
            var order = new[] { "MU_HIGH", "SLOPE", "ROUGH", "MU_LOW" };
            float z = 0.001f;
            foreach (var name in order)
            {
                foreach (var a in Data.areas)
                {
                    if (a.name != name) continue;
                    RoomAreaSlab(name, a, z);
                    z += 0.001f;
                }
            }
        }

        void BuildParking()
        {
            // ⑧駐車枠は色テープの「枠線」(幅 5cm)。面で塗らない。
            float t = Data.parking_tape_m, z = 0.006f;
            foreach (var s in Data.parking_slots)
            {
                var mat = Lit(kSlot.TryGetValue(s.color, out var c) ? c : new Color32(200, 200, 200, 255), null, 0.4f);
                FloorRect($"{s.name}_W", s.x0, s.y0, s.x0 + t, s.y1, z, mat);
                FloorRect($"{s.name}_E", s.x1 - t, s.y0, s.x1, s.y1, z, mat);
                FloorRect($"{s.name}_S", s.x0, s.y0, s.x1, s.y0 + t, z, mat);
                FloorRect($"{s.name}_N", s.x0, s.y1 - t, s.x1, s.y1, z, mat);
                FloorLabel(s, kSlot.TryGetValue(s.color, out var lc) ? lc : new Color32(230, 230, 230, 255));
            }
        }

        // スタートライン 1/2/3 (規約 p.21・p.24)。下段レーンを横切る常設の白テープ。乱択化の床テープとは別
        void BuildStartLines()
        {
            if (Data.start_lines == null) return;
            var mat = Lit(new Color32(236, 236, 230, 255), null, 0.35f);
            foreach (var l in Data.start_lines)
            {
                float hw = 0.5f * (l.width > 0f ? l.width : 0.05f);
                FloorRect(l.name, l.x - hw, l.y0, l.x + hw, l.y1, 0.006f, mat);
            }
        }

        // 駐車枠の番号 (P1 / P2 / P3) を枠内の床に描く。テープと同じ色のドット文字。
        // 走路 (+y 側) から読める向き: 文字の右 = -x、文字の上 = -y。
        void FloorLabel(SlotData s, Color32 col)
        {
            const float w = 0.36f;                       // ラベル幅 [m]
            RoomFloorLabel(s, col, w);
        }

        void BuildArrowSign()
        {
            var s = Data.arrow_sign;
            var sus = Lit(kSus, null, 0.7f);
            // 門型フレーム: 左右の支柱 (壁の板のすぐ外側)、足元の 30cm の棒 (壁と平行)、上の横棒 (規約 p.30)
            foreach (float py in new[] { s.post_y0, s.post_y1 })
            {
                var post = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                Destroy(post.GetComponent<Collider>()); post.name = "ArrowPost";
                post.transform.SetParent(m_Root, false);
                post.transform.position = RosFrame.ToUnity(s.x, py, s.post_h * 0.5f);
                post.transform.localScale = new Vector3(s.post_r * 2f, s.post_h * 0.5f, s.post_r * 2f);
                post.GetComponent<Renderer>().sharedMaterial = sus;
                Box("ArrowFoot", RosFrame.ToUnity(s.x, py, s.post_r), new Vector3(s.post_r * 2f, s.post_r * 2f, s.foot_len), Quaternion.identity, sus);
            }
            float span = s.post_y1 - s.post_y0, midY = (s.post_y0 + s.post_y1) * 0.5f;
            Box("ArrowTopBar", RosFrame.ToUnity(s.x, midY, s.post_h), new Vector3(span, 0.02f, 0.02f), Quaternion.identity, sus);
            // 吊りワイヤ
            float boardTop = s.board_z0 + s.board_h;
            Box("ArrowHanger", RosFrame.ToUnity(s.x, midY, (boardTop + s.post_h) * 0.5f),
                new Vector3(0.004f, s.post_h - boardTop, 0.004f), Quaternion.identity, sus);

            // 掲示板: 表は +x 側 (狭い道の入口) を向く。車は -x へ走るので
            // 車から見た左 = -y 側がテクスチャの左 (vehicle_sim と同じ)。
            float hw = s.board_w * 0.5f, zt = boardTop, zb = s.board_z0, eps = 0.006f;
            Vector3 tl = RosFrame.ToUnity(s.x + eps, midY - hw, zt), tr = RosFrame.ToUnity(s.x + eps, midY + hw, zt);
            Vector3 br = RosFrame.ToUnity(s.x + eps, midY + hw, zb), bl = RosFrame.ToUnity(s.x + eps, midY - hw, zb);
            ArrowFrontMaterial = new Material(m_Unlit);
            MeshObject("ArrowBoardFront", QuadMesh(tl, tr, br, bl, RosFrame.ToUnity(1f, 0f, 0f)), ArrowFrontMaterial);
            // 筐体 (背面は黒いプラダン)
            // 黒い板: 門の幅いっぱい、門の上端から下へ 30cm (p.30)
            Box("ArrowBoardBody", RosFrame.ToUnity(s.x - 0.01f, midY, s.post_h - 0.15f),
                new Vector3(span - 0.04f, 0.30f, 0.02f), Quaternion.identity, Lit(new Color32(24, 24, 26, 255)));
        }

        void BuildLightRig()
        {
            // ③ライトかく乱: 上下の仕切りの間に渡した SUS 材 1 本の真ん中に、ステージライトを下げる (規約 p.28)。両端は脚
            var l = Data.light;
            var sus = Lit(kSus, null, 0.7f);
            Box("LightBarNS", RosFrame.ToUnity(l.x, l.y, l.bar_z), new Vector3(l.bar_ns, 0.02f, 0.02f), Quaternion.identity, sus);
            foreach (float s in new[] { -0.5f, 0.5f })
                Box("LightLeg", RosFrame.ToUnity(l.x, l.y + s * l.leg_span, l.bar_z * 0.5f), new Vector3(l.leg_r * 2f, l.bar_z, l.leg_r * 2f), Quaternion.identity, sus);
            var ball = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            Destroy(ball.GetComponent<Collider>());
            ball.name = "StageLight";
            ball.transform.SetParent(m_Root, false);
            ball.transform.position = RosFrame.ToUnity(l.x, l.y, l.z - 0.06f);
            ball.transform.localScale = Vector3.one * 0.12f;
            ball.GetComponent<Renderer>().sharedMaterial = Lit(new Color32(220, 220, 230, 255), null, 0.95f);

            var go = new GameObject("DisturbLight");
            go.transform.SetParent(m_Root, false);
            go.transform.position = RosFrame.ToUnity(l.x, l.y, l.z - 0.14f);
            DisturbLight = go.AddComponent<Light>();
            DisturbLight.type = LightType.Point;
            DisturbLight.range = 2.2f;
            DisturbLight.intensity = 2.5f;
            DisturbLight.shadows = LightShadows.None;
            DisturbLight.cullingMask = ~(1 << RvizLayout.OverheadLayer);      // 棒・脚・ライトの本体は染めない
            MakeMirrorBall(ball);               // 色の点を床に散らすミラーボール (規約 解説③)
        }

        // /sim/episode の seed で照明・床の色味・床テープを引き直す (乱択化。幅は realism.episode_*)。
        // 物理 (vehicle_sim) と IMU (imu_sim) も同じ seed で引き直すので、1 本の bag = 1 エピソード。
        public void ApplyEpisode(uint seed)
        {
            if (Realism == null || !Realism.enable) return;
            var rng = new System.Random(unchecked((int)seed));
            float U(float r) => 1f + r * (2f * (float)rng.NextDouble() - 1f);
            if (m_Ceiling != null)
            {
                m_Ceiling.intensity = 0.55f * kRoomLight * U(Realism.episode_light_range);
                float t = Realism.episode_tint_range;
                m_Ceiling.color = new Color(U(t), 0.97f * U(t), 0.92f * U(t));
            }
            float a = U(Realism.episode_ambient_range) * Realism.ambient_gain * kRoomAmbient;
            RenderSettings.ambientSkyColor = new Color(0.40f, 0.40f, 0.42f) * a;
            RenderSettings.ambientEquatorColor = new Color(0.30f, 0.30f, 0.31f) * a;
            RenderSettings.ambientGroundColor = new Color(0.15f, 0.15f, 0.15f) * a;
            if (m_CarpetMat != null)
            {
                float t = Realism.episode_tint_range;
                m_CarpetMat.color = new Color(m_CarpetBase.r * U(t), m_CarpetBase.g * U(t), m_CarpetBase.b * U(t), 1f);
                foreach (var (mat, dim) in m_TunnelFloor) mat.color = m_CarpetMat.color * dim;   // トンネルの中の床も同じ色味で
            }
            BuildTapes(new System.Random(unchecked((int)(seed * 2654435761u))));
            Debug.Log($"[CourseBuilder] episode seed={seed}: light {m_Ceiling?.intensity:F2} ambient x{a:F2}");
        }

        // 床の白テープ (幅 5 cm)。走路の中心線上のランダムな位置に、走路にほぼ直交して 0〜N 本。
        // (旧) 規約のスタートラインを確率 start_line_prob で描く。常設は BuildStartLines (course.json の start_lines) なので既定 0。
        void BuildTapes(System.Random rng)
        {
            if (m_Tapes != null) Destroy(m_Tapes.gameObject);
            m_Tapes = new GameObject("Tapes").transform;
            m_Tapes.SetParent(m_Root, false);
            var r = Realism;
            float[] c = (Data.reference_line != null && Data.reference_line.Length >= 6) ? Data.reference_line : Data.centerline_shortcut;
            float R() => (float)rng.NextDouble();
            Material Tape()
            {
                byte g = (byte)(205 + rng.Next(0, 45));
                return Lit(new Color32(g, g, (byte)Mathf.Max(0, g - rng.Next(0, 12)), 255), null, 0.35f);
            }
            void Strip(Vector2 mid, Vector2 along, float len, float w, Material mat)
            {
                // along = テープの長手方向 (単位)、幅方向はそれに直交
                Vector2 n = new Vector2(-along.y, along.x) * (w * 0.5f), a = along * (len * 0.5f);
                const float z = 0.0065f;
                Vector3 P(Vector2 p) => RosFrame.ToUnity(p.x, p.y, z);
                var go = MeshObject("Tape", QuadMesh(P(mid - a + n), P(mid + a + n), P(mid + a - n), P(mid - a - n), RosFrame.ToUnity(0f, 0f, 1f)), mat);
                go.transform.SetParent(m_Tapes, true);
            }
            int m = c != null ? c.Length / 2 : 0;
            int nTapes = m >= 3 ? rng.Next(0, Mathf.Max(0, r.episode_tapes_max) + 1) : 0;
            for (int k = 0; k < nTapes; k++)
            {
                int i = rng.Next(0, m);
                int j = (i + 1) % m;
                var p0 = new Vector2(c[i * 2], c[i * 2 + 1]);
                var t = (new Vector2(c[j * 2], c[j * 2 + 1]) - p0).normalized;
                float ang = (R() * 2f - 1f) * r.tape_angle_deg * Mathf.Deg2Rad;
                var across = new Vector2(-t.y, t.x);
                across = new Vector2(across.x * Mathf.Cos(ang) - across.y * Mathf.Sin(ang), across.x * Mathf.Sin(ang) + across.y * Mathf.Cos(ang));
                float len = Mathf.Lerp(r.tape_len_min_m, r.tape_len_max_m, R());
                float w = r.tape_width_m * (0.8f + 0.4f * R());
                Strip(p0, across, len, w, Tape());
            }
            if (r.start_line_x != null)
                foreach (float x in r.start_line_x)
                    if (R() < r.start_line_prob)
                        Strip(new Vector2(x, 0.5f * (r.start_line_y0 + r.start_line_y1)), new Vector2(0f, 1f),
                              r.start_line_y1 - r.start_line_y0, r.tape_width_m, Tape());
        }

        void BuildVenueLighting()
        {
            // 屋内会場: 天井照明を模した拡散光 + 弱い影
            var go = new GameObject("CeilingLight");
            var sun = go.AddComponent<Light>();
            m_Ceiling = sun;
            sun.type = LightType.Directional;
            sun.intensity = 0.55f * kRoomLight;
            sun.color = new Color(1f, 0.97f, 0.92f);
            sun.shadows = LightShadows.Soft;
            sun.shadowStrength = RenderCompat.Tune("shadowstr", 0.6f);
            sun.shadowBias = 0.005f;          // 既定値だと影が車から離れて「浮いて」見える
            sun.shadowNormalBias = 0.05f;
            sun.shadowResolution = UnityEngine.Rendering.LightShadowResolution.VeryHigh;
            go.transform.rotation = Quaternion.Euler(70f, 30f, 0f);
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Trilight;
            // 明るさは OpenCV 描画 (カーペット平均 ≈ 95) に合わせて控えめにする。
            // /camera/brightness を使う zone_estimator のしきい値が両描画で通用するように。
            float ag = ((Realism != null && Realism.enable) ? Realism.ambient_gain : 1f) * kRoomAmbient;
            RenderSettings.ambientSkyColor = new Color(0.40f, 0.40f, 0.42f) * ag;
            RenderSettings.ambientEquatorColor = new Color(0.30f, 0.30f, 0.31f) * ag;
            RenderSettings.ambientGroundColor = new Color(0.15f, 0.15f, 0.15f) * ag;
            QualitySettings.shadowDistance = 8f;
            QualitySettings.shadowCascades = 4;
            QualitySettings.shadowResolution = ShadowResolution.VeryHigh;
        }
    }
}
