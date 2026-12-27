// 白黒 2 色のハチロク (AE86 型の 3 ドアクーペ)。文字は Resources/CarText の貼り絵 (PNG を .bytes で持つ)
using System.Collections.Generic;
using UnityEngine;

namespace Minicar
{
    public partial class CarModel
    {
        // ---- 貼り絵 (白黒の濃淡)。塗る処理は並列に走るので、先に読み込んでおく
        static Dictionary<string, (byte[] a, int w, int h)> s_Decals;
        static void LoadDecals()
        {
            if (s_Decals != null) return;
            s_Decals = new Dictionary<string, (byte[], int, int)>();
            foreach (var t in Resources.LoadAll<TextAsset>("CarText"))
            {
                var x = new Texture2D(2, 2, TextureFormat.RGBA32, false, true);
                if (!x.LoadImage(t.bytes)) continue;
                var p = x.GetPixels32(); var a = new byte[p.Length];
                for (int i = 0; i < p.Length; i++) a[i] = p[i].r;
                s_Decals[t.name] = (a, x.width, x.height);
                Object.Destroy(x);
            }
            Debug.Log($"[CarModel] 貼り絵 {s_Decals.Count} 枚");
        }

        /// 貼り絵の濃さ 0〜1。u = 読む向き (左端 0)、v = 下端 0
        static float Decal(string n, float u, float v)
        {
            if (u <= 0f || u >= 1f || v <= 0f || v >= 1f || !s_Decals.TryGetValue(n, out var d)) return 0f;
            float x = u * (d.w - 1), y = v * (d.h - 1); int i = Mathf.Min(d.w - 2, (int)x), j = Mathf.Min(d.h - 2, (int)y); x -= i; y -= j;
            float a = d.a[j * d.w + i] * (1 - x) + d.a[j * d.w + i + 1] * x, b = d.a[(j + 1) * d.w + i] * (1 - x) + d.a[(j + 1) * d.w + i + 1] * x;
            return (a * (1 - y) + b * y) / 255f;
        }
        static Color32 Mix(Color32 a, Color32 b, float t) => Color32.Lerp(a, b, t);

        // 全長 4,205 × 全幅 1,625 × 全高 1,335 mm・WB 2,400 mm。角ばった車体、低い鼻先、寝たハッチ、閉じた格納式ライト
        const float kAe86Scale = 0.257f / 2.400f;
        static readonly float[][] kAe86Sections =
        {
            //   z      yb     wb     w2     y2     w3     y3     w4     y4     w5     y5     w6     y6     y7
            St(-0.965f, 0.300f, 0.660f, 0.755f, 0.330f, 0.775f, 0.560f, 0.768f, 0.835f, 0.730f, 0.865f, 0.500f, 0.872f, 0.876f),
            St(-0.900f, 0.260f, 0.680f, 0.785f, 0.290f, 0.803f, 0.560f, 0.792f, 0.850f, 0.748f, 0.885f, 0.540f, 0.895f, 0.900f),
            St(-0.620f, 0.220f, 0.700f, 0.802f, 0.250f, 0.815f, 0.560f, 0.803f, 0.862f, 0.757f, 0.902f, 0.610f, 0.940f, 0.950f),
            St(-0.300f, 0.190f, 0.700f, 0.804f, 0.230f, 0.817f, 0.560f, 0.804f, 0.868f, 0.758f, 0.908f, 0.608f, 1.065f, 1.080f),
            St(0.000f, 0.180f, 0.700f, 0.805f, 0.220f, 0.818f, 0.560f, 0.804f, 0.870f, 0.758f, 0.910f, 0.598f, 1.180f, 1.200f),
            St(0.250f, 0.170f, 0.700f, 0.806f, 0.220f, 0.817f, 0.550f, 0.804f, 0.870f, 0.758f, 0.910f, 0.584f, 1.265f, 1.292f),
            St(0.550f, 0.170f, 0.700f, 0.806f, 0.220f, 0.816f, 0.550f, 0.804f, 0.868f, 0.758f, 0.908f, 0.578f, 1.302f, 1.330f),
            St(0.850f, 0.170f, 0.700f, 0.806f, 0.220f, 0.816f, 0.550f, 0.804f, 0.866f, 0.758f, 0.906f, 0.578f, 1.307f, 1.335f),
            St(1.120f, 0.170f, 0.700f, 0.806f, 0.220f, 0.816f, 0.550f, 0.804f, 0.864f, 0.758f, 0.904f, 0.580f, 1.285f, 1.315f),
            St(1.220f, 0.170f, 0.700f, 0.806f, 0.220f, 0.816f, 0.550f, 0.804f, 0.863f, 0.758f, 0.902f, 0.588f, 1.245f, 1.272f),
            St(1.500f, 0.170f, 0.700f, 0.806f, 0.220f, 0.816f, 0.540f, 0.803f, 0.860f, 0.757f, 0.898f, 0.624f, 1.085f, 1.105f),
            St(1.800f, 0.170f, 0.700f, 0.806f, 0.220f, 0.816f, 0.540f, 0.803f, 0.855f, 0.755f, 0.890f, 0.660f, 0.912f, 0.926f),
            St(1.900f, 0.175f, 0.700f, 0.806f, 0.225f, 0.816f, 0.530f, 0.802f, 0.850f, 0.752f, 0.884f, 0.520f, 0.900f, 0.910f),
            St(2.400f, 0.180f, 0.700f, 0.806f, 0.230f, 0.818f, 0.520f, 0.800f, 0.800f, 0.745f, 0.832f, 0.500f, 0.850f, 0.860f),
            St(2.800f, 0.190f, 0.690f, 0.798f, 0.240f, 0.810f, 0.490f, 0.790f, 0.745f, 0.735f, 0.775f, 0.500f, 0.792f, 0.800f),
            St(3.020f, 0.200f, 0.670f, 0.784f, 0.250f, 0.796f, 0.460f, 0.778f, 0.708f, 0.722f, 0.737f, 0.500f, 0.751f, 0.758f),
            St(3.090f, 0.205f, 0.660f, 0.776f, 0.255f, 0.788f, 0.450f, 0.772f, 0.690f, 0.715f, 0.717f, 0.500f, 0.729f, 0.736f),
            St(3.160f, 0.220f, 0.630f, 0.745f, 0.270f, 0.765f, 0.450f, 0.756f, 0.655f, 0.700f, 0.688f, 0.490f, 0.699f, 0.705f),
        };

        /// 塗り分け。u は断面上の位置: 5.5 = 窓の下の角、6.5 = 屋根の縁。形と色の位置は実車の写真 (3 ドア後期型) から
        static void PaintAe86(float z, float x, float y, float u, out Color32 col, out float metal, out float smooth)
        {
            float ax = Mathf.Abs(x); bool right = x >= 0f;
            var white = new Color32(238, 239, 235, 255); var black = new Color32(17, 17, 18, 255); var rubber = new Color32(14, 14, 15, 255);
            var glass = new Color32(24, 30, 35, 255); var amber = new Color32(236, 112, 14, 255); var dark = new Color32(9, 9, 10, 255);
            col = white; metal = 0f; smooth = 0.86f;
            bool side = In(u, 2.2f, 5.35f), top = u > 5.6f;

            // ---- 横の窓: 扉の窓と、後ろへ細くなる大きな三角窓。間は車体色の柱
            if (In(u, 5.56f, 6.40f) && In(z, -0.56f, 1.70f))
            {
                float d = Mathf.Min(Mathf.Min((u - 5.56f) * 0.34f, (6.40f - u) * 0.34f), Mathf.Min(z + 0.56f, 1.70f - z));
                float pil = Mathf.Abs(z - (0.445f - (y - 0.9f) * 0.10f));
                if (pil > 0.028f)
                {
                    d = Mathf.Min(d, pil - 0.028f); col = d < 0.020f ? rubber : glass; smooth = d < 0.020f ? 0.4f : 0.97f;
                }
                return;
            }
            // ---- 前の窓・後ろの窓
            float wf = 1.785f - 0.05f * (x / 0.6f) * (x / 0.6f);
            bool gFront = u > 6.54f && In(z, 1.185f, wf), gRear = u > 6.54f && In(z, -0.59f, 0.215f);
            if (gFront || gRear)
            {
                float d = Mathf.Min((u - 6.54f) * 0.9f, gFront ? Mathf.Min(z - 1.185f, wf - z) : Mathf.Min(z + 0.59f, 0.215f - z));
                col = d < 0.022f ? rubber : glass; smooth = d < 0.022f ? 0.4f : 0.97f;
                return;
            }
            // ---- 前の面。上から: 細い格子と橙の角灯 / 黒いバンパー (方向指示器・TRUENO) / 白い線 / 黒い下側 (黄色い補助灯・番号板)
            bool nose = z > 3.10f;
            if (z > 2.985f && In(y, 0.605f, 0.672f))
            {
                if (!nose || ax > 0.585f) { col = (ax > 0.585f || z > 3.0f) ? amber : white; smooth = 0.94f; if (y < 0.612f || y > 0.665f) col = rubber; return; }
                col = ax > 0.47f ? new Color32(30, 31, 33, 255) : dark; smooth = ax > 0.47f ? 0.9f : 0.2f;
                if (ax <= 0.47f && Mathf.Repeat(y, 0.0225f) < 0.006f) { col = new Color32(52, 52, 54, 255); smooth = 0.5f; }
                return;
            }
            if (nose && y < 0.605f)
            {
                col = black; smooth = 0.5f;
                if (In(y, 0.488f, 0.555f))
                {
                    if (In(ax, 0.40f, 0.565f)) { col = amber; smooth = 0.93f; if (y < 0.495f || y > 0.548f || ax < 0.407f || ax > 0.558f) col = rubber; return; }
                    if (ax < 0.385f) { col = Mathf.Repeat(y, 0.0225f) < 0.005f ? new Color32(44, 44, 46, 255) : dark; smooth = 0.3f; }
                    if (ax < 0.135f) col = Mix(col, new Color32(240, 240, 240, 255), Decal("trueno", (0.135f - x) / 0.27f, (y - 0.4965f) / 0.050f));
                    return;
                }
                if (In(y, 0.425f, 0.465f)) { col = white; smooth = 0.84f; return; }
                if (ax < 0.165f && In(y, 0.245f, 0.41f)) { col = Mix(new Color32(238, 238, 232, 255), new Color32(16, 74, 48, 255), Decal("plate", (0.165f - x) / 0.33f, (y - 0.245f) / 0.165f)); smooth = 0.6f; return; }
                if (In(ax, 0.40f, 0.56f) && In(y, 0.300f, 0.385f)) { bool e = y < 0.309f || y > 0.376f || ax < 0.41f || ax > 0.55f; col = e ? rubber : new Color32(246, 222, 30, 255); smooth = 0.95f; return; }
                return;
            }
            // ---- 後ろの面: 赤い灯火と黒い飾り板・番号板 / 白い線 / 黒いバンパー
            if (z < -0.935f && y < 0.825f)
            {
                if (y > 0.640f)
                {
                    col = rubber; smooth = 0.9f;
                    if (In(ax, 0.345f, 0.735f) && In(y, 0.655f, 0.812f))
                    {
                        col = new Color32(170, 10, 14, 255);
                        if (y < 0.712f) col = ax > 0.55f ? new Color32(226, 100, 16, 255) : new Color32(222, 218, 210, 255);
                        if (Mathf.Abs(y - 0.712f) < 0.005f || (y < 0.712f && Mathf.Abs(ax - 0.55f) < 0.005f) || Mathf.Repeat(y, 0.026f) < 0.004f) col = new Color32(70, 8, 10, 255);
                    }
                    if (ax < 0.165f && In(y, 0.650f, 0.805f)) { col = Mix(new Color32(238, 238, 232, 255), new Color32(16, 74, 48, 255), Decal("plate", (x + 0.165f) / 0.33f, (y - 0.650f) / 0.155f)); smooth = 0.6f; }
                    return;
                }
                if (In(y, 0.560f, 0.600f)) return;                    // 白い線
                col = black; smooth = 0.45f;
                return;
            }
            // ---- 車輪のまわりの黒い縁
            foreach (float za in kAe86Axles)
            {
                float dz = z - za, dy = y - 0.292f, q = dz * dz + dy * dy;
                if (side && y > 0.2f && q < 0.388f * 0.388f) { col = black; smooth = 0.45f; if (q > 0.380f * 0.380f && y > 0.56f) col = dark; return; }
            }
            // ---- 腰の黒帯・白い線・黒い下側
            if (u < 5.4f && y < 0.575f)
            {
                if (In(y, 0.485f, 0.522f)) return;
                col = black; smooth = y > 0.522f ? 0.45f : 0.72f;
                if (In(y, 0.18f, 0.485f) && (Mathf.Abs(z - 1.66f) < 0.0045f || Mathf.Abs(z - 0.42f) < 0.0045f)) col = new Color32(0, 0, 0, 255);
                if (y < 0.205f) { col = dark; smooth = 0.3f; }
                return;
            }
            // ---- 扉の文字
            if (side && In(z, 0.52f, 1.52f) && In(y, 0.612f, 0.768f))
                col = Mix(white, black, Decal("tofu", right ? (z - 0.52f) / 1.0f : (1.52f - z) / 1.0f, (y - 0.612f) / 0.156f));
            // ---- 合わせ目・取っ手・ライトのふた
            const float lw = 0.0045f; bool s = false;
            if (side && (Mathf.Abs(z - 1.66f) < lw || Mathf.Abs(z - 0.42f) < lw)) s = true;
            if (side && In(z, 0.47f, 0.62f) && In(y, 0.790f, 0.824f)) { col = rubber; smooth = 0.5f; return; }
            if (top && In(z, 1.83f, 3.10f) && ((ax < 0.70f && (Mathf.Abs(z - 1.86f) < lw)) || (Mathf.Abs(ax - 0.70f) < lw))) s = true;
            if (top && In(z, 2.80f, 3.10f) && In(ax, 0.375f, 0.70f) && (Mathf.Abs(z - 2.80f) < lw || Mathf.Abs(ax - 0.375f) < lw)) s = true;       // ライトのふた
            if (u > 5.4f && Mathf.Abs(z + 0.625f) < lw) s = true;
            if (s) { col = new Color32(74, 76, 76, 255); smooth = 0.3f; }
        }
        static readonly float[] kAe86Axles = { 0f, 2.400f };

        void BuildAe86(Transform hull, bool withMast, MatFn Mat, Material black, Material glass, Material lamp, Material tail, Material alu, Material lit)
        {
            float k = kAe86Scale;
            var shell = new Shell(kAe86Sections, k, kAe86Axles, 0.335f, TireRadius / k, 0.58f)
            { WidthGain = 1.625f / 1.633f, Sharp = new[] { 1f, 0.6f, 0.6f, 1f, 0.55f, 0.35f, 0.30f } };
            AddShell(hull, shell, PaintAe86, lit);
            Cube("RearLip", hull, new Vector3(0f, 0.905f * k, -0.945f * k), new Vector3(1.38f * k, 0.035f * k, 0.09f * k), black, 8f);
            foreach (float sx in new[] { -1f, 1f })
            {
                var m = Cube("Mirror", hull, new Vector3(sx * 0.895f * k, 0.965f * k, 1.50f * k), new Vector3(0.20f * k, 0.115f * k, 0.085f * k), black); m.localRotation = Quaternion.Euler(0f, sx * 14f, 0f);
                Cube("MirrorStay", hull, new Vector3(sx * 0.785f * k, 0.925f * k, 1.53f * k), new Vector3(0.07f * k, 0.05f * k, 0.09f * k), black);
                var w = Cube("Wiper", hull, new Vector3((sx * 0.25f + 0.10f) * k, 0.945f * k, 1.775f * k), new Vector3(0.48f * k, 0.012f * k, 0.014f * k), black); w.localRotation = Quaternion.Euler(0f, 0f, 3f);
            }
            var pipe = Prim(PrimitiveType.Cylinder, "Exhaust", hull, alu);
            pipe.localPosition = new Vector3(-0.46f * k, 0.275f * k, -0.99f * k); pipe.localRotation = Quaternion.Euler(90f, 0f, 0f); pipe.localScale = new Vector3(0.085f * k, 0.06f * k, 0.085f * k);
            if (withMast) Mast(hull, black, alu, 0.060f, 0.142f);
        }
    }
}
