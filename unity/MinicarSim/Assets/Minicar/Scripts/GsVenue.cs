// コースと会場を 3DGS の立体で描く (-gsply <file.ply>)。指定が無ければ何もしない (従来の見た目のまま)
//   立体に置き換わる部品 (床・板・部屋) は、立体を描くカメラには写さない。信号機・③のステージライト・車は従来の部品のまま重ねる。
//   物理と LiDAR は vehicle_sim のままなので、変わるのはカメラ画像だけ。
using System.IO;
using GaussianSplatting.Runtime;
using UnityEngine;
using UnityEngine.Rendering;

namespace Minicar
{
    public static class GsVenue
    {
        const int kCourseLayer = 14;
        public static Cubemap Env { get; private set; }      // 車の塗装・ガラスに映す会場 (立体から 1 回だけ取り込む)
        static Camera[] s_Cams = new Camera[0]; static Camera s_EnvCam;
        static GaussianSplatRenderer s_Gs;
        // 会場を描くとき (ファイルがあり、描ける描画 API で起動した) だけ真。描けないときはカメラの色合わせ・後処理も従来のまま
        public static bool Requested { get { string p = SimBridge.Arg("-gsply", ""); return !string.IsNullOrEmpty(p) && File.Exists(p) && Drawable; } }
        // OpenGL では GaussianSplatting の compute が作れず、コマごとに例外が出て何も写らない (Linux の既定は OpenGL Core)
        static bool Drawable => SystemInfo.graphicsDeviceType != GraphicsDeviceType.OpenGLCore && SystemInfo.graphicsDeviceType != GraphicsDeviceType.OpenGLES3;

        /// 車の下の影 (立体の床には影が落ちず、車が浮いて見えるため)。車の子に、縁をぼかした黒い板を置く
        public static void AddShadow(Transform car, int layer, float length = 0.50f, float width = 0.30f, float forward = 0.105f)
        {
            if (!Requested) return;
            const int n = 48;
            var tex = new Texture2D(n, n, TextureFormat.RGBA32, false) { wrapMode = TextureWrapMode.Clamp };
            for (int y = 0; y < n; y++)
                for (int x = 0; x < n; x++)
                {
                    float u = Mathf.Abs((x + 0.5f) / n * 2 - 1), v = Mathf.Abs((y + 0.5f) / n * 2 - 1);
                    float a = Mathf.SmoothStep(1f, 0f, Mathf.InverseLerp(0.45f, 1f, u)) * Mathf.SmoothStep(1f, 0f, Mathf.InverseLerp(0.6f, 1f, v));
                    tex.SetPixel(x, y, new Color(0, 0, 0, 0.72f * a));
                }
            tex.Apply();
            var q = GameObject.CreatePrimitive(PrimitiveType.Quad);
            Object.Destroy(q.GetComponent<Collider>());
            q.name = "Shadow"; q.layer = layer; q.transform.SetParent(car, false);
            q.transform.localPosition = new Vector3(0f, 0.006f, forward); q.transform.localRotation = Quaternion.Euler(90f, 0f, 0f);
            q.transform.localScale = new Vector3(width, length, 1f);
            var r = q.GetComponent<Renderer>(); r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            r.material = new Material(Shader.Find("Sprites/Default")) { mainTexture = tex };
        }

        /// 部品 (車・信号機) に当たる光を、立体の会場の明るさに合わせて弱める。元の値が書き換えられたら掛け直す
        class Dimmer : MonoBehaviour
        {
            Color m_A, m_B, m_C; readonly System.Collections.Generic.Dictionary<Light, float> m_L = new System.Collections.Generic.Dictionary<Light, float>();
            void Update()
            {
                float k = RenderCompat.Tune("gslight", 0.45f);
                if (RenderSettings.ambientSkyColor != m_A || RenderSettings.ambientEquatorColor != m_B || RenderSettings.ambientGroundColor != m_C)
                {
                    RenderSettings.ambientSkyColor = m_A = RenderSettings.ambientSkyColor * k; RenderSettings.ambientEquatorColor = m_B = RenderSettings.ambientEquatorColor * k;
                    RenderSettings.ambientGroundColor = m_C = RenderSettings.ambientGroundColor * k; RenderCompat.Refresh();
                }
                foreach (var l in FindObjectsByType<Light>(FindObjectsSortMode.None))
                    if (!m_L.TryGetValue(l, out float v) || !Mathf.Approximately(v, l.intensity)) { l.intensity *= k; m_L[l] = l.intensity; }
            }
        }
        /// 車の高さから見た会場の 6 方向を描いて、映り込みの元にする
        class EnvGrabber : MonoBehaviour
        {
            int m_Wait;
            void LateUpdate()
            {
                if (!Loaded || ++m_Wait < 3) return;
                enabled = false;
                if (!string.IsNullOrEmpty(s_Gs.loadError)) return;
                const int n = 256;
                var rt = new RenderTexture(n, n, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB);
                var tex = new Texture2D(n, n, TextureFormat.RGB24, false);
                s_EnvCam = new GameObject("EnvCam").AddComponent<Camera>();
                s_EnvCam.enabled = false; s_EnvCam.fieldOfView = 90f; s_EnvCam.aspect = 1f; s_EnvCam.nearClipPlane = 0.02f; s_EnvCam.farClipPlane = 60f;
                s_EnvCam.clearFlags = CameraClearFlags.SolidColor; s_EnvCam.backgroundColor = Color.black; s_EnvCam.cullingMask = 0; s_EnvCam.targetTexture = rt;
                s_EnvCam.transform.position = RosFrame.ToUnity(4.6f, 1.2f, 0.28f);
                var f = new[] { Vector3.right, Vector3.left, Vector3.up, Vector3.down, Vector3.forward, Vector3.back };
                var up = new[] { Vector3.up, Vector3.up, Vector3.back, Vector3.forward, Vector3.up, Vector3.up };
                var env = new Cubemap(n, TextureFormat.RGBAHalf, true) { name = "VenueEnv" };
                for (int k = 0; k < 6; k++)
                {
                    s_EnvCam.transform.rotation = Quaternion.LookRotation(f[k], up[k]);
                    s_EnvCam.Render(); if (k == 0) s_EnvCam.Render();
                    RenderTexture.active = rt; tex.ReadPixels(new Rect(0, 0, n, n), 0, 0, false); RenderTexture.active = null;
                    var p = tex.GetPixels(); var q = new Color[p.Length];
                    for (int y = 0; y < n; y++)
                        for (int x = 0; x < n; x++)
                        {
                            var c = p[(n - 1 - y) * n + x].linear;
                            float l = Mathf.Max(c.r, Mathf.Max(c.g, c.b));
                            q[y * n + x] = c * (1f + 5f * Mathf.Clamp01((l - 0.80f) / 0.20f));      // 天井の灯りは写真で白く頭打ちなので、明るく戻す
                        }
                    env.SetPixels(q, (CubemapFace)k);
                }
                env.Apply(true); Env = env;
                Destroy(s_EnvCam.gameObject); rt.Release();
                RenderCompat.Refresh();
                Debug.Log("[GsVenue] 会場の映り込みを取り込んだ");
            }
        }
        static bool Loaded => s_Gs == null || (!s_Gs.isLoading && s_Gs.HasValidRenderSetup) || !string.IsNullOrEmpty(s_Gs.loadError);
        public static bool Ready => s_Gs == null || Env != null || !string.IsNullOrEmpty(s_Gs.loadError);

        public static void Attach(string ply, WallData[] walls, float wallTop, GameObject divider, params Camera[] cams)
        {
            if (string.IsNullOrEmpty(ply)) return;
            if (!File.Exists(ply)) { Debug.LogError("[GsVenue] ファイルが無い: " + ply); return; }
            // Vulkan で起動する (-force-vulkan。sim_host.launch.py は venue:= のとき付ける)。それまでは従来の見た目で動かす
            if (!Drawable)
            { Debug.LogError("[GsVenue] " + SystemInfo.graphicsDeviceType + " では描けない。Vulkan で起動する (-force-vulkan)。従来の見た目で動く"); return; }
            foreach (var r in GameObject.Find("Course").GetComponentsInChildren<Renderer>(true))
                if (!Keep(r)) r.gameObject.layer = kCourseLayer;
            AddWallMask(walls, wallTop, divider);
            foreach (var c in cams)
            {
                c.cullingMask &= ~(1 << kCourseLayer);
                c.clearFlags = CameraClearFlags.SolidColor;
                c.backgroundColor = Color.black;
            }
            GaussianSplatRenderSystem.CameraFilter = c => System.Array.IndexOf(s_Cams, c) >= 0 || (s_EnvCam != null && c == s_EnvCam);
            s_Cams = cams;
            // コースの箱 (図面の座標 [m]、w=1 で有効)。この外の粒はコースより奥に描く
            Shader.SetGlobalVector("_MinicarCourseMin", new Vector4(-0.2f, -0.15f, -0.8f, 0f));
            Shader.SetGlobalVector("_MinicarCourseMax", new Vector4(10.45f, 6.28f, 1.5f, 1f));
            var g = new GameObject("GsVenue");
            g.SetActive(false);
            s_Gs = g.AddComponent<GaussianSplatRenderer>();
            s_Gs.m_SourcePath = ply;
            s_Gs.m_SHOrder = 1;
            // コースの座標 (x, y, z 上) -> Unity (-y, z, x) (RosFrame.ToUnity と同じ)
            g.transform.localRotation = Quaternion.Euler(0, -90, 0) * Quaternion.Euler(-90, 0, 0);
            g.transform.localScale = new Vector3(1, -1, 1);
            g.SetActive(true);
            new GameObject("GsLight").AddComponent<Dimmer>();
            new GameObject("GsEnv").AddComponent<EnvGrabber>();
            Debug.Log("[GsVenue] 読み込み: " + ply);
        }

        // 走行中に変わる物 (信号機の矢印、③のステージライトと床の光の点) は従来の部品を使う
        static bool Keep(Renderer r)
        {
            string n = r.gameObject.name;
            return n.StartsWith("Arrow") || n.StartsWith("Light") || n.StartsWith("StageLight") || n == "MirrorDots";
        }

        /// 立体の板は深度を持たないので、板の向こうの光の点や影が透けて見える。立体のあとに、板の形の深度だけを書く
        static void AddWallMask(WallData[] walls, float top, GameObject divider)
        {
            var mat = new Material(Resources.Load<Shader>("DepthMask"));
            var root = GameObject.Find("Course").transform;
            foreach (var w in walls)
            {
                Vector3 a = RosFrame.ToUnity(w.x0, w.y0, top * 0.5f), b = RosFrame.ToUnity(w.x1, w.y1, top * 0.5f);
                if ((b - a).sqrMagnitude < 1e-4f) continue;
                var q = GameObject.CreatePrimitive(PrimitiveType.Cube);
                Object.Destroy(q.GetComponent<Collider>());
                q.name = "WallMask";
                q.transform.SetPositionAndRotation((a + b) * 0.5f, Quaternion.LookRotation(b - a, Vector3.up));
                q.transform.localScale = new Vector3(0.019f, top, (b - a).magnitude);
                q.transform.SetParent(w.divider && divider != null ? divider.transform : root, true);
                var r = q.GetComponent<Renderer>(); r.sharedMaterial = mat;
                r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off; r.receiveShadows = false;
            }
        }
    }
}
