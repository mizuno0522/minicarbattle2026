// デモ動画の書き出し (-demorender <dir>。-demo は ML-Agents の記録名なので別の名前)。決めておいた 3 台の走り (car0..2.csv) を、1 コマずつ止めて描いて PNG にする。
// ROS はつながない。時間をかけて描くので、パソコンの速さに関係なく滑らかな動画になる。
//   <dir>/shots.json: { "fps":30, "sub":4, "w":1280, "h":720, "shots":[ {"cam":"tv|chase|hood", "car":0, "t0":.., "t1":.., ...} ] }
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;

namespace Minicar
{
    public class DemoPlayer : MonoBehaviour
    {
        [Serializable] public class Shot
        {
            public string cam = "tv"; public int car; public float t0, t1, fov = 55f;
            public float[] pos, look, pos2, look2;      // コースの座標 [m] (x, y, z 上)。pos2/look2 があれば t0→t1 で動く
            public float track;                         // 0..1: 注視点を車 car へ寄せる割合
            public float back = 0.78f, up = 0.42f, ahead = 0.9f, pitch = 6f;
        }
        [Serializable] class File_ { public float fps = 30; public int sub = 4, w = 1280, h = 720, step = 1; public List<Shot> shots; public float[] sigT; public int[] sigDir; }

        class Track
        {
            public readonly List<float[]> R = new List<float[]>();
            public float[] At(float t)
            {
                int lo = 0, hi = R.Count - 1;
                while (hi - lo > 1) { int m = (lo + hi) / 2; if (R[m][0] <= t) lo = m; else hi = m; }
                var a = R[lo]; var b = R[hi]; float u = Mathf.Clamp01((t - a[0]) / Mathf.Max(1e-5f, b[0] - a[0]));
                var o = new float[a.Length]; for (int i = 0; i < o.Length; i++) o[i] = Mathf.Lerp(a[i], b[i], u);
                return o;
            }
        }

        File_ m_F; string m_Dir; Track[] m_T; CarModel[] m_Cars; Camera m_Cam; CourseBuilder m_Course;
        int m_Shot, m_Frame, m_Out, m_Sig = -1; float m_Prev = float.NaN; RenderTexture m_Rt; Texture2D m_Tex;

        public static void Begin(string dir, CourseBuilder course, CarModel[] cars, Camera cam)
        {
            var d = new GameObject("DemoPlayer").AddComponent<DemoPlayer>();
            d.m_Dir = dir; d.m_Course = course; d.m_Cars = cars; d.m_Cam = cam;
            d.m_F = JsonUtility.FromJson<File_>(File.ReadAllText(Path.Combine(dir, "shots.json")));
            d.m_T = new Track[cars.Length];
            for (int i = 0; i < cars.Length; i++)
            {
                d.m_T[i] = new Track();
                foreach (var l in File.ReadAllLines(Path.Combine(dir, $"car{i}.csv")))
                    if (l.Length > 0 && !char.IsLetter(l[0])) d.m_T[i].R.Add(Array.ConvertAll(l.Split(','), s => float.Parse(s, CultureInfo.InvariantCulture)));
                cars[i].Root.gameObject.SetActive(true);
            }
            cam.enabled = false; cam.allowHDR = false; cam.cullingMask &= ~(1 << RvizLayout.OverviewOnlyLayer);
            d.m_Rt = new RenderTexture(d.m_F.w, d.m_F.h, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB) { antiAliasing = 4 };
            d.m_Tex = new Texture2D(d.m_F.w, d.m_F.h, TextureFormat.RGB24, false);
            Directory.CreateDirectory(Path.Combine(dir, "frames"));
        }

        void Pose(float t)
        {
            float dt = float.IsNaN(m_Prev) || t < m_Prev || t - m_Prev > 0.2f ? 0.0083f : t - m_Prev; m_Prev = t;
            for (int i = 0; i < m_Cars.Length; i++)
            {
                var r = m_T[i].At(t);
                m_Cars[i].Root.SetPositionAndRotation(RosFrame.ToUnity(r[1], r[2], 0.0), RosFrame.Yaw(r[3]));
                m_Cars[i].Apply(r[4], r[5], r[6], dt);
            }
            m_Course.SetLightTime(t);
            RenderCompat.Tick();            // 走行時 (SimBridge) と同じく、書き換えた光の強さを URP・HDRP 用に換算する
            int s = 0; while (s + 1 < m_F.sigT.Length && m_F.sigT[s + 1] <= t) s++;
            if (m_F.sigDir[s] != m_Sig) { m_Sig = m_F.sigDir[s]; m_Course.ArrowFrontMaterial.mainTexture = ArrowTexture.Make(m_Sig); m_Course.ArrowFrontMaterial.color = Color.white; }
        }

        static Vector3 V(float[] p) => RosFrame.ToUnity(p[0], p[1], p[2]);

        void Aim(Shot s, float t)
        {
            m_Cam.fieldOfView = s.fov; m_Cam.nearClipPlane = 0.02f; m_Cam.farClipPlane = 60f;
            float u = Mathf.Clamp01((t - s.t0) / Mathf.Max(0.01f, s.t1 - s.t0)); u = u * u * (3 - 2 * u);
            if (s.cam == "tv")
            {
                var p = V(s.pos); if (s.pos2 != null && s.pos2.Length == 3) p = Vector3.Lerp(p, V(s.pos2), u);
                var l = V(s.look); if (s.look2 != null && s.look2.Length == 3) l = Vector3.Lerp(l, V(s.look2), u);
                if (s.track > 0f)
                {
                    var a = Vector3.zero; for (int k = 0; k < 9; k++) { var q = m_T[s.car].At(t + (k - 4) * 0.06f); a += RosFrame.ToUnity(q[1], q[2], 0.05); }
                    l = Vector3.Lerp(l, a / 9f, s.track);
                }
                m_Cam.transform.position = p; m_Cam.transform.rotation = Quaternion.LookRotation(l - p, Vector3.up);
                return;
            }
            var c = m_T[s.car].At(t);
            float yaw = 0f; int n = s.cam == "chase" ? 13 : 1; for (int k = 0; k < n; k++) yaw += m_T[s.car].At(t - k * 0.03f)[3]; yaw /= n;
            float cx = Mathf.Cos(yaw), sy = Mathf.Sin(yaw);
            var from = RosFrame.ToUnity(c[1] - cx * s.back, c[2] - sy * s.back, s.up);
            var to = s.cam == "chase" ? RosFrame.ToUnity(c[1] + cx * s.ahead, c[2] + sy * s.ahead, 0.08)
                                      : RosFrame.ToUnity(c[1] + Mathf.Cos(c[3]) * 2, c[2] + Mathf.Sin(c[3]) * 2, s.up - 2 * Mathf.Tan(s.pitch * Mathf.Deg2Rad));
            m_Cam.transform.position = from; m_Cam.transform.rotation = Quaternion.LookRotation(to - from, Vector3.up);
        }

        // 書き出し中は画面に何も描かないので、黒い画面が故障に見えないように進み具合を出す
        void OnGUI()
        {
            GUI.DrawTexture(new Rect(0, 0, Screen.width, Screen.height), m_Tex, ScaleMode.ScaleToFit);
            GUI.Label(new Rect(16, 12, 600, 40), $"Rendering demo video...  frame {m_Out}  (shot {Mathf.Min(m_Shot + 1, m_F.shots.Count)}/{m_F.shots.Count})");
        }

        void Update()
        {
            if (!GsVenue.Ready) return;
            if (m_Shot >= m_F.shots.Count) { Debug.Log($"[Demo] 終わり {m_Out} コマ"); Application.Quit(); enabled = false; return; }
            var s = m_F.shots[m_Shot]; float t = s.t0 + m_Frame / m_F.fps;
            if (t >= s.t1 - 1e-4f) { m_Shot++; m_Frame = 0; return; }
            if (m_Frame % m_F.step == 0)
            {
                int sub = Mathf.Max(1, m_F.sub); var acc = new int[m_F.w * m_F.h * 3];
                for (int k = 0; k < sub; k++)       // シャッターの開いている間 (1/60 秒) を分けて描き、重ねて流れを出す
                {
                    float q = t + (k + 0.5f) / sub / 60f; Pose(q); Aim(s, q);
                    m_Cam.targetTexture = m_Rt; m_Cam.Render(); if (m_Out == 0 && k == 0) m_Cam.Render();
                    RenderTexture.active = m_Rt; m_Tex.ReadPixels(new Rect(0, 0, m_F.w, m_F.h), 0, 0, false); RenderTexture.active = null;
                    var d = m_Tex.GetRawTextureData<byte>(); for (int i = 0; i < acc.Length; i++) acc[i] += d[i];
                }
                var o = new byte[acc.Length]; for (int i = 0; i < o.Length; i++) o[i] = (byte)(acc[i] / sub);
                m_Tex.LoadRawTextureData(o); m_Tex.Apply(false); File.WriteAllBytes(Path.Combine(m_Dir, "frames", $"f_{m_Out:D5}.jpg"), m_Tex.EncodeToJPG(95)); m_Out++;
            }
            m_Frame++;
        }
    }
}
