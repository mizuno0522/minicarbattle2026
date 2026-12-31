// バッチモードでシーン・マテリアル・プレイヤーを作る。
//
//   Unity -batchmode -nographics -projectPath unity/MinicarSim \
//         -executeMethod Minicar.EditorTools.MinicarBuild.SetupAndBuild -quit
//
// 出力は Editor の OS で決まる (-minicarTarget linux|mac で上書き):
//   Linux: unity/MinicarSim/Build/MinicarSim.x86_64
//   Mac:   unity/MinicarSim/Build/MinicarSim.app  (ROS は docker/ のコンテナで回す)
// (unity/build_player.sh がコースの書き出しからここまでをまとめて行う)
using System.IO;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Minicar.EditorTools
{
    public static class MinicarBuild
    {
        const string kScene = "Assets/Scenes/Minicar.unity";
        const string kResDir = "Assets/Minicar/Resources";
        const string kOutLinux = "Build/MinicarSim.x86_64";
        const string kOutMac = "Build/MinicarSim.app";

        [MenuItem("Minicar/Setup Scene")]
        public static void Setup()
        {
            // ROS-TCP-Connector を ROS 2 の配線 (Header に seq が無い等) でコンパイルする
            // HDRP 版 (unity/migrate_hdrp.sh) が足す MINICAR_HDRP などは残す
            var defs = new System.Collections.Generic.List<string>(
                PlayerSettings.GetScriptingDefineSymbols(NamedBuildTarget.Standalone).Split(new[] { ';' }, System.StringSplitOptions.RemoveEmptyEntries));
            if (!defs.Contains("ROS2")) defs.Insert(0, "ROS2");
            PlayerSettings.SetScriptingDefineSymbols(NamedBuildTarget.Standalone, string.Join(";", defs));

            PlayerSettings.productName = "MinicarSim";
            PlayerSettings.companyName = "minicarbattle2026";
            PlayerSettings.runInBackground = true;       // 端末にフォーカスがあっても描き続ける
            PlayerSettings.visibleInBackground = true;
            PlayerSettings.fullScreenMode = FullScreenMode.Windowed;
            PlayerSettings.defaultScreenWidth = 1280;
            PlayerSettings.defaultScreenHeight = 720;
            PlayerSettings.resizableWindow = true;
            PlayerSettings.usePlayerLog = true;
            // 色空間は 3 版 (Built-in・URP・HDRP) とも Linear。光と後処理の計算を同じにして、同じ絵を出す (docs/unity_sim.md)
            PlayerSettings.colorSpace = ColorSpace.Linear;

            MakeMaterials();
            MakeScene();
        }

        static void MakeMaterials()
        {
            Directory.CreateDirectory(kResDir);
            // 実行時に Resources.Load で複製して色を付ける。シェーダを
            // ビルドに確実に含めるため、アセットとして持っておく。
            Save(new Material(Shader.Find("Standard")), "Mat_Lit");
            Save(new Material(Shader.Find("Unlit/Texture")), "Mat_Unlit");
            // 頂点色で塗る (走行軌跡・凡例バー)。Sprites/Default は両面・ライティングなし
            Save(new Material(Shader.Find("Sprites/Default")), "Mat_VertexColor");
            // 車載カメラの後処理 (Assets/Minicar/Shaders/SensorPost.shader)。course.json の realism.enable で使う
            var post = Shader.Find("Minicar/SensorPost");
            if (post == null) Debug.LogError("[MinicarBuild] Minicar/SensorPost shader not found");
            else Save(new Material(post), "Mat_SensorPost");
            // 画面表示の後処理 (Shaders/ViewPost.shader。表示用のカメラだけで、配信するセンサ画像には掛けない)
            var vpost = Shader.Find("Minicar/ViewPost");
            if (vpost == null) Debug.LogError("[MinicarBuild] Minicar/ViewPost shader not found");
            else Save(new Material(vpost), "Mat_ViewPost");
            MakeStandardVariants();
        }

        // Standard の法線・detail・切り抜き・半透明は shader_feature なので、ビルドに入る材質が使っていない組み合わせは
        // プレイヤーから削られる (車のクリア層が白く塗りつぶす)。実行時に作る組み合わせを材質として置いておく
        // (787B・ND・RX-7 の車体 CarModel.Shell.cs 用。jetracer_sim から移植)
        static void MakeStandardVariants()
        {
            Directory.CreateDirectory(kResDir + "/StdVariants");
            string[] modes = { null, "_ALPHATEST_ON", "_ALPHABLEND_ON", "_ALPHAPREMULTIPLY_ON" };
            for (int i = 0; i < modes.Length; i++)
                for (int k = 0; k < 4; k++)
                {
                    if (i == 0 && k == 0) continue;            // Mat_Lit と同じ
                    var m = new Material(Shader.Find("Standard"));
                    if (modes[i] != null) m.EnableKeyword(modes[i]);
                    if ((k & 1) != 0) m.EnableKeyword("_NORMALMAP");
                    if ((k & 2) != 0) m.EnableKeyword("_DETAIL_MULX2");
                    Save(m, $"StdVariants/Std_{i}{k}");
                }
            // 車体のシェル: 金属感・滑らかさの絵 (不透明)
            var mg = new Material(Shader.Find("Standard"));
            mg.EnableKeyword("_METALLICGLOSSMAP");
            Save(mg, "StdVariants/Std_MetalMap");
        }

        static void Save(Material m, string name)
        {
            string path = $"{kResDir}/{name}.mat";
            if (AssetDatabase.LoadAssetAtPath<Material>(path) != null)
                AssetDatabase.DeleteAsset(path);
            AssetDatabase.CreateAsset(m, path);
        }

        static void MakeScene()
        {
            Directory.CreateDirectory(Path.GetDirectoryName(kScene));
            // シーンの中身は「MinicarSim (CourseBuilder + SimBridge)」だけ。すでに正しい中身なら作り直さない
            // (2026-12-28: 前は毎回作り直して保存し、中の番号 (fileID) が変わって git に差分が出ていた)
            if (File.Exists(kScene))
            {
                var cur = EditorSceneManager.OpenScene(kScene, OpenSceneMode.Single);
                var roots = cur.GetRootGameObjects();
                if (roots.Length == 1 && roots[0].name == "MinicarSim"
                    && roots[0].GetComponent<CourseBuilder>() != null && roots[0].GetComponent<SimBridge>() != null
                    && roots[0].GetComponents<Component>().Length == 3)
                {
                    EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(kScene, true) };
                    return;
                }
            }
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
            var go = new GameObject("MinicarSim");
            go.AddComponent<CourseBuilder>();
            go.AddComponent<SimBridge>();
            EditorSceneManager.SaveScene(scene, kScene);
            EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(kScene, true) };
            AssetDatabase.SaveAssets();
        }

        // -minicarTarget linux|mac。無ければ Editor と同じ OS 向け
        static bool BuildForMac()
        {
            var a = System.Environment.GetCommandLineArgs();
            int i = System.Array.IndexOf(a, "-minicarTarget");
            if (i >= 0 && i + 1 < a.Length) return a[i + 1] == "mac";
            return Application.platform == RuntimePlatform.OSXEditor;
        }

        public static void SetupAndBuild()
        {
            Setup();
            bool mac = BuildForMac();
            string outPath = mac ? kOutMac : kOutLinux;
            var report = BuildPipeline.BuildPlayer(new BuildPlayerOptions
            {
                scenes = new[] { kScene },
                locationPathName = outPath,
                target = mac ? BuildTarget.StandaloneOSX : BuildTarget.StandaloneLinux64,
                options = BuildOptions.None,
            });
            Debug.Log($"[MinicarBuild] result={report.summary.result} errors={report.summary.totalErrors} out={outPath}");
            if (Application.isBatchMode)
                EditorApplication.Exit(report.summary.result == UnityEditor.Build.Reporting.BuildResult.Succeeded ? 0 : 1);
        }
    }
}
