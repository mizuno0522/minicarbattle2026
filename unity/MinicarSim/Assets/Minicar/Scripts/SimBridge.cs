// vehicle_sim (ROS) の描画状態を受けてカメラを動かし、/camera/image_raw を配信する。
//
//   /sim/render_state (std_msgs/Float64MultiArray)  ← vehicle_sim (camera_backend:=unity)
//   /camera/image_raw (sensor_msgs/Image, bgr8)       → arrow_detector / lane_detector 等
//
// 物理は vehicle_sim のまま。Unity は「その姿勢から見える画像」を描くだけ。
// カメラ諸元 (解像度・画角・取付高さ・ピッチ・上部クロップ・レート) は
// course.json (= sim.yaml) から取り、vehicle_sim の OpenCV 描画と同じ幾何にする
// (arrow_detector の focal_px と bev_sim.yaml がそのまま使えるように)。
using System;
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.Rendering;

namespace Minicar
{
    [RequireComponent(typeof(CourseBuilder))]
    public class SimBridge : MonoBehaviour
    {
        const string kStateTopic = "/sim/render_state";
        const string kImageTopic = "/camera/image_raw";
        const int kOwnCarLayer = 8;      // センサカメラには写さない (実機でも自車は写らない)
        const int kRivalLayer = 9;       // レース相手 (別ドメインの車)。ゴースト対戦なのでセンサにも写さない
        const string kRivalTopic = "/sim/rival_state";   // race_relay.py が転送する相手の描画状態

        // vehicle_sim.RENDER_STATE_FIELDS と同じ並び
        enum F { StampSec, StampNsec, X, Y, Yaw, SimTime, ArrowDir, NarrowDivider, Pitch, OppValid, OppX, OppY, OppYaw, V, Steer, ALat, Distance, Count }

        CourseBuilder m_Course;
        ROSConnection m_Ros;
        Camera m_SensorCam, m_ViewCam;
        RenderTexture m_Rt;
        CarModel m_OwnCar, m_Opponent, m_Rival;
        double[] m_RivalState;
        string m_OwnLabel, m_RivalLabel;
        int m_Follow;                    // 0 = 自車, 1 = 相手, 2 = 俯瞰
        Vector3 m_ChasePos;
        bool m_ChaseInit;
        string m_ShotDir;
        float m_NextShot;
        float m_ShotInterval = 2f;
        int m_ShotN;
        double[] m_State;
        bool m_StateDirty;
        int m_ArrowDirShown = -1;
        float m_NextCapture;
        bool m_ReadbackBusy;
        int m_CropRows;
        byte[] m_Out;
        int m_Published;
        float m_RateT0;
        float m_PubRate;
        bool m_FullSensorView;

        void Awake()
        {
            QualitySettings.vSyncCount = 0;       // 垂直同期に縛られると配信レートが 60/n Hz に丸まる
            Application.targetFrameRate = 120;
            m_Course = GetComponent<CourseBuilder>();
            m_Course.Build();

            m_Ros = ROSConnection.GetOrCreateInstance();
            m_Ros.listenForTFMessages = false;
            m_Ros.RosIPAddress = Arg("-rosip", "127.0.0.1");
            m_Ros.RosPort = int.Parse(Arg("-rosport", "10000"));
        }

        void Start()
        {
            var cam = m_Course.Data.camera;
            m_CropRows = Mathf.RoundToInt(cam.height * Mathf.Clamp(cam.crop_top_frac, 0f, 0.6f));
            m_Out = new byte[(cam.height - m_CropRows) * cam.width * 3];

            BuildCars();
            BuildSensorCamera(cam);
            BuildViewCamera();

            // -shotdir <dir> [-shotinterval 秒]: 画面 (追従視点 + センサ画像) を一定間隔で PNG で保存 (見た目の確認用)
            // -record <file.mp4> [-recordfps 30] [-recordwidth 1280]: 画面をそのまま ffmpeg で録画 (ScreenRecorder)
            ScreenRecorder.StartIfRequested(gameObject, Arg("-record", ""),
                float.Parse(Arg("-recordfps", "30"), System.Globalization.CultureInfo.InvariantCulture),
                int.Parse(Arg("-recordwidth", "1280")));
            m_ShotDir = Arg("-shotdir", "");
            m_ShotInterval = float.Parse(Arg("-shotinterval", "2"), System.Globalization.CultureInfo.InvariantCulture);
            m_Ros.RegisterPublisher<ImageMsg>(kImageTopic);
            m_Ros.Subscribe<Float64MultiArrayMsg>(kStateTopic, OnState);
            m_Ros.Subscribe<Float64MultiArrayMsg>(kRivalTopic, msg =>
            {
                if (msg.data != null && msg.data.Length >= (int)F.Count) m_RivalState = msg.data;
            });
            m_RateT0 = Time.unscaledTime;
        }

        static string Arg(string name, string def)
        {
            var a = Environment.GetCommandLineArgs();
            for (int i = 0; i < a.Length - 1; i++)
                if (a[i] == name) return a[i + 1];
            return def;
        }

        // ------------------------------------------------------------------
        void BuildSensorCamera(CameraData c)
        {
            m_Rt = new RenderTexture(c.width, c.height, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.sRGB)
            { name = "SensorRT", antiAliasing = 1 };
            var go = new GameObject("SensorCamera");
            m_SensorCam = go.AddComponent<Camera>();
            // vehicle_sim と同じピンホール: 水平画角 fov → 焦点距離 f → 垂直画角
            float f = (c.width * 0.5f) / Mathf.Tan(c.fov_deg * 0.5f * Mathf.Deg2Rad);
            m_SensorCam.fieldOfView = 2f * Mathf.Atan((c.height * 0.5f) / f) * Mathf.Rad2Deg;
            m_SensorCam.aspect = (float)c.width / c.height;
            m_SensorCam.nearClipPlane = 0.02f;
            m_SensorCam.farClipPlane = 30f;
            m_SensorCam.clearFlags = CameraClearFlags.SolidColor;
            m_SensorCam.backgroundColor = new Color32(110, 110, 110, 255);  // 会場の背景 (OpenCV 描画と同じ)
            m_SensorCam.cullingMask = ~((1 << kOwnCarLayer) | (1 << kRivalLayer));
            m_SensorCam.targetTexture = m_Rt;
            m_SensorCam.enabled = false;        // 描くのは配信タイミングだけ (Render を手で呼ぶ)
        }

        void BuildViewCamera()
        {
            // 画面表示用の追従カメラ (配信には使わない)
            m_ViewCam = new GameObject("ChaseCamera").AddComponent<Camera>();
            m_ViewCam.fieldOfView = 50f;
            m_ViewCam.nearClipPlane = 0.02f;
            m_ViewCam.farClipPlane = 60f;
            m_ViewCam.clearFlags = CameraClearFlags.SolidColor;
            m_ViewCam.backgroundColor = new Color32(40, 42, 46, 255);
            // 接続前 (/sim/render_state 未着) はコース全体を斜め上から見せる。
            // 原点のままだと床下から写って何も見えない
            m_ViewCam.transform.position = RosFrame.ToUnity(5.1f, -3.2f, 6.5f);
            m_ViewCam.transform.LookAt(RosFrame.ToUnity(5.1f, 3.2f, 0f));
        }

        void BuildCars()
        {
            // 自車: 動画の濃紺メタリック。センサカメラには写さない
            m_OwnCar = new CarModel("OwnCar", new Color(0.06f, 0.10f, 0.42f), kOwnCarLayer, true);
            m_Opponent = new CarModel("Opponent", new Color(0.85f, 0.85f, 0.83f), 0, false);
            m_Opponent.Root.gameObject.SetActive(false);
            // レース相手 (黄)。/sim/rival_state が来たときだけ出す
            m_Rival = new CarModel("Rival", new Color(0.95f, 0.72f, 0.05f), kRivalLayer, true);
            m_Rival.Root.gameObject.SetActive(false);
            m_OwnLabel = Arg("-ownlabel", "BLUE");
            m_RivalLabel = Arg("-rivallabel", "YELLOW");
        }

        // ------------------------------------------------------------------
        void OnState(Float64MultiArrayMsg msg)
        {
            if (msg.data == null || msg.data.Length < (int)F.Count) return;
            m_State = msg.data;
            m_StateDirty = true;
        }

        double S(F f) => m_State[(int)f];

        void Update()
        {
            PollKeys();
            if (m_State == null) return;

            if (m_StateDirty)
            {
                m_StateDirty = false;
                ApplyState();
            }

            UpdateVisuals(Time.deltaTime);

            var cam = m_Course.Data.camera;
            float period = 1f / Mathf.Max(1f, cam.rate_hz);
            if (Time.unscaledTime >= m_NextCapture && !m_ReadbackBusy)
            {
                // 予定時刻を period ずつ進める (「今 + period」だとフレームの端数ぶん
                // 毎回遅れて、30 Hz 指定が 20 Hz に落ちていた)
                m_NextCapture += period;
                if (Time.unscaledTime - m_NextCapture > period) m_NextCapture = Time.unscaledTime + period;
                Capture();
            }

            if (Time.unscaledTime - m_RateT0 >= 2f)
            {
                m_PubRate = m_Published / (Time.unscaledTime - m_RateT0);
                m_Published = 0;
                m_RateT0 = Time.unscaledTime;
            }
        }

        void UpdateVisuals(float dt)
        {
            m_OwnCar.Apply((float)S(F.V), (float)S(F.Steer), (float)S(F.ALat), dt);
            if (m_Opponent.Root.gameObject.activeSelf) m_Opponent.Apply(0.6f, 0f, 0f, dt);
            if (m_RivalState != null)
            {
                double[] r = m_RivalState;
                m_Rival.Root.gameObject.SetActive(true);
                m_Rival.Root.SetPositionAndRotation(RosFrame.ToUnity(r[(int)F.X], r[(int)F.Y], 0.0), RosFrame.Yaw(r[(int)F.Yaw]));
                m_Rival.Apply((float)r[(int)F.V], (float)r[(int)F.Steer], (float)r[(int)F.ALat], dt);
            }

            if (m_Follow == 2)
            {
                // 俯瞰: コース全体を斜め上から
                m_ViewCam.transform.position = RosFrame.ToUnity(5.1f, -3.2f, 6.5f);
                m_ViewCam.transform.LookAt(RosFrame.ToUnity(5.1f, 3.2f, 0f));
                m_ChaseInit = false;
                return;
            }
            // 追従カメラ: 車の斜め後ろ上から。位置だけ一次遅れで追い、揺れを抑える
            var car = (m_Follow == 1 && m_RivalState != null) ? m_Rival.Root : m_OwnCar.Root;
            Vector3 center = car.position + car.forward * 0.105f;
            Vector3 want = center - car.forward * 0.95f + car.right * 0.25f + Vector3.up * 0.42f;
            if (!m_ChaseInit) { m_ChasePos = want; m_ChaseInit = true; }
            m_ChasePos = Vector3.Lerp(m_ChasePos, want, 1f - Mathf.Exp(-dt / 0.18f));
            m_ViewCam.transform.position = m_ChasePos;
            m_ViewCam.transform.LookAt(center + Vector3.up * 0.06f + car.forward * 0.25f);

            if (m_ShotDir != "" && Time.unscaledTime >= m_NextShot)
            {
                m_NextShot = Time.unscaledTime + m_ShotInterval;
                ScreenCapture.CaptureScreenshot(System.IO.Path.Combine(m_ShotDir, $"shot_{m_ShotN++:000}.png"));
            }
        }

        bool m_KeysAvailable = true;

        void PollKeys()
        {
            // 旧 Input Manager が無効な設定だと例外になるので、その場合はキー操作を諦める
            if (!m_KeysAvailable) return;
            try
            {
                if (Input.GetKeyDown(KeyCode.C)) m_FullSensorView = !m_FullSensorView;
                if (Input.GetKeyDown(KeyCode.V)) { m_Follow = (m_Follow + 1) % 3; m_ChaseInit = false; }
            }
            catch (InvalidOperationException)
            {
                m_KeysAvailable = false;
            }
        }

        void ApplyState()
        {
            var cam = m_Course.Data.camera;
            double x = S(F.X), y = S(F.Y), yaw = S(F.Yaw);

            m_OwnCar.Root.SetPositionAndRotation(RosFrame.ToUnity(x, y, 0.0), RosFrame.Yaw(yaw));
            m_SensorCam.transform.SetPositionAndRotation(
                RosFrame.ToUnity(x, y, cam.mount_height_m),
                RosFrame.YawPitch(yaw, cam.pitch_deg * Mathf.Deg2Rad));

            bool opp = S(F.OppValid) > 0.5;
            m_Opponent.Root.gameObject.SetActive(opp);
            if (opp)
                m_Opponent.Root.SetPositionAndRotation(RosFrame.ToUnity(S(F.OppX), S(F.OppY), 0.0), RosFrame.Yaw(S(F.OppYaw)));

            if (m_Course.Divider != null)
                m_Course.Divider.SetActive(S(F.NarrowDivider) > 0.5);

            int dir = (int)S(F.ArrowDir);
            if (dir != m_ArrowDirShown)
            {
                m_ArrowDirShown = dir;
                var old = m_Course.ArrowFrontMaterial.mainTexture;
                m_Course.ArrowFrontMaterial.mainTexture = ArrowTexture.Make(dir);
                if (old != null) Destroy(old);
            }

            // ③ライトかく乱: 7 色を 2 秒ごと・明滅は sim 時間基準 (vehicle_sim の _scene_light と同じ周期)
            var light = m_Course.DisturbLight;
            if (light != null)
            {
                double t = S(F.SimTime);
                light.intensity = 2.5f * (1f + 0.46f * Mathf.Sin((float)(t * 6.0)));
                light.color = kTints[(int)(t / 2.0) % kTints.Length];
            }
        }

        static readonly Color[] kTints =
        {
            new Color(1f, 1f, 1f), new Color(1f, 0.55f, 0.55f), new Color(0.55f, 1f, 0.55f),
            new Color(0.55f, 0.55f, 1f), new Color(1f, 0.95f, 0.5f), new Color(0.5f, 0.95f, 1f),
            new Color(1f, 0.55f, 0.95f),
        };

        // ------------------------------------------------------------------
        void Capture()
        {
            // この画像はこの姿勢 (= この stamp の状態) から描いたもの
            var stamp = new TimeMsg((int)S(F.StampSec), (uint)S(F.StampNsec));
            m_SensorCam.Render();
            m_ReadbackBusy = true;
            AsyncGPUReadback.Request(m_Rt, 0, TextureFormat.RGB24, req => OnReadback(req, stamp));
        }

        void OnReadback(AsyncGPUReadbackRequest req, TimeMsg stamp)
        {
            m_ReadbackBusy = false;
            if (req.hasError) return;
            var src = req.GetData<byte>();
            var c = m_Course.Data.camera;
            int w = c.width, h = c.height, outH = h - m_CropRows;
            // GPU の行は下から上。画像の上端から m_CropRows 行を捨て、BGR に並べ替える
            for (int r = 0; r < outH; r++)
            {
                int srcRow = h - 1 - (r + m_CropRows);
                int so = srcRow * w * 3, oo = r * w * 3;
                for (int i = 0; i < w; i++, so += 3, oo += 3)
                {
                    m_Out[oo] = src[so + 2];
                    m_Out[oo + 1] = src[so + 1];
                    m_Out[oo + 2] = src[so];
                }
            }
            var msg = new ImageMsg(new HeaderMsg(stamp, "camera"), (uint)outH, (uint)w, "bgr8", 0, (uint)(w * 3), m_Out);
            m_Ros.Publish(kImageTopic, msg);
            m_Published++;
        }

        // ------------------------------------------------------------------
        void OnGUI()
        {
            if (m_Rt == null) return;
            if (m_FullSensorView)
            {
                GUI.DrawTexture(new Rect(0, 0, Screen.width, Screen.height), m_Rt, ScaleMode.ScaleToFit, false);
            }
            else
            {
                float s = Mathf.Max(1f, Mathf.Floor(Screen.height * 0.45f / m_Rt.height));
                var r = new Rect(10, Screen.height - m_Rt.height * s - 10, m_Rt.width * s, m_Rt.height * s);
                GUI.DrawTexture(r, m_Rt, ScaleMode.StretchToFill, false);
            }
            string state = m_State == null ? "waiting /sim/render_state" : $"sim t={S(F.SimTime):F1}s";
            GUI.Label(new Rect(Screen.width - 520, 10, 510, 22),
                      $"{state}   /camera/image_raw {m_PubRate:F1} Hz   [C] sensor view  [V] camera");
            if (m_State != null && m_RivalState != null)
            {
                // レース表示: 走行距離で順位と差
                double own = S(F.Distance), riv = m_RivalState[(int)F.Distance];
                string lead = own >= riv ? m_OwnLabel : m_RivalLabel;
                var style = new GUIStyle(GUI.skin.label) { fontSize = 22, fontStyle = FontStyle.Bold };
                style.normal.textColor = Color.white;
                GUI.Box(new Rect(Screen.width - 430, 40, 420, 104), GUIContent.none);
                GUI.Label(new Rect(Screen.width - 420, 44, 410, 30), $"{m_OwnLabel}   {own:F1} m   {S(F.V):F2} m/s", style);
                GUI.Label(new Rect(Screen.width - 420, 76, 410, 30), $"{m_RivalLabel}   {riv:F1} m   {m_RivalState[(int)F.V]:F2} m/s", style);
                GUI.Label(new Rect(Screen.width - 420, 108, 410, 30), $"LEAD: {lead}  (+{System.Math.Abs(own - riv):F1} m)", style);
            }
        }

        void OnDestroy()
        {
            if (m_Rt != null) m_Rt.Release();
        }
    }
}
