using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace QuadControl.Viewer.Editor
{
    // Offline rendering of original committed records. No plant or replay interpolation.
    [InitializeOnLoad]
    public static class RecordedFlightVideo
    {
        private const string Key = "QuadControl.RecordedVideo";
        private static string output;
        private static string[] frames;
        private static Dictionary<string, string> scenes;
        private static ViewerApp app;
        private static Camera camera, inset;
        private static RenderTexture target;
        private static Texture2D image;
        private static StreamWriter metadata;
        private static int index, waiting;
        private static readonly BindingFlags Flags = BindingFlags.Instance | BindingFlags.NonPublic;
        [Serializable] private sealed class SceneRow { public string sha256, json; }

        static RecordedFlightVideo()
        {
            output = SessionState.GetString(Key, "");
            if (output != "") EditorApplication.update += Tick;
        }

        public static void Run()
        {
            var args = Environment.GetCommandLineArgs();
            output = Path.GetFullPath(args[Array.IndexOf(args, "-quadVideoOutput") + 1]);
            SessionState.SetString(Key, output);
            ViewerBuild.InitializeProject();
            EditorSceneManager.OpenScene("Assets/Scenes/Viewer.unity");
            EditorApplication.isPlaying = true;
        }

        private static void Tick()
        {
            try
            {
                if (!EditorApplication.isPlaying || EditorApplication.isCompiling) return;
                if (app == null)
                {
                    if (++waiting < 15) return;
                    app = UnityEngine.Object.FindFirstObjectByType<ViewerApp>();
                    if (app == null) return;
                    app.enabled = false;
                    frames = File.ReadAllLines(Path.Combine(output, "frames.jsonl"));
                    scenes = new Dictionary<string, string>();
                    foreach (var line in File.ReadLines(Path.Combine(output, "scenes.jsonl")))
                    {
                        var row = JsonUtility.FromJson<SceneRow>(line);
                        scenes.Add(row.sha256, row.json);
                    }
                    camera = (Camera)typeof(ViewerApp).GetField("viewCamera", Flags).GetValue(app);
                    camera.enabled = false;
                    camera.orthographic = true;
                    camera.orthographicSize = 5.3f;
                    camera.transform.position = new Vector3(.5f, 17, -8);
                    camera.transform.LookAt(new Vector3(.5f, 1.6f, 0));
                    target = new RenderTexture(1600, 900, 24);
                    target.Create();
                    image = new Texture2D(1600, 900, TextureFormat.RGB24, false);
                    inset = new GameObject("Recorded-flight close view").AddComponent<Camera>();
                    inset.CopyFrom(camera); inset.enabled = false; inset.orthographic = false;
                    inset.fieldOfView = 58; inset.rect = new Rect(.68f, .62f, .31f, .31f);
                    Directory.CreateDirectory(Path.Combine(output, "video-frames"));
                    metadata = new StreamWriter(Path.Combine(output, "video-frames.jsonl"));
                }
                var frame = JsonUtility.FromJson<DisplayFrame>(frames[index]);
                frame.world_json = scenes[frame.world_sha256];
                typeof(ViewerApp).GetMethod("Display", Flags).Invoke(app, new object[] { frame });
                var world = (WorldDisplay)typeof(ViewerApp).GetField("worldDisplay", Flags).GetValue(app);
                world.SetDebugVisible(false);
                var body = (Transform)typeof(ViewerApp).GetField("aircraft", Flags).GetValue(app);
                var p = DisplayContract.Position(frame.position_enu_m);
                if ((body.position-new Vector3((float)p[0], (float)p[1], (float)p[2])).sqrMagnitude > 1e-10)
                    throw new Exception("Rendered body differs from committed source position");
                Vector3 desired = body.position + new Vector3(-3.5f, 2.8f, -4);
                inset.transform.position = world.ClearCameraPosition(body.position, desired);
                inset.transform.LookAt(body.position);
                camera.targetTexture = target;
                camera.Render();
                inset.targetTexture = target;
                inset.Render();
                RenderTexture.active = target;
                image.ReadPixels(new Rect(0, 0, 1600, 900), 0, 0);
                image.Apply();
                string name = index.ToString("D6") + ".png";
                File.WriteAllBytes(Path.Combine(output, "video-frames", name), image.EncodeToPNG());
                metadata.WriteLine(JsonUtility.ToJson(frame));
                metadata.Flush();
                if (index % 150 == 0) Debug.Log("RECORDED_VIDEO_FRAME " + index + " @ " + frame.sim_time_s);
                index++;
                if (index == frames.Length) Finish(true, "");
            }
            catch (Exception e) { Finish(false, e.ToString()); }
        }

        private static void Finish(bool pass, string error)
        {
            metadata?.Dispose();
            EditorApplication.update -= Tick;
            SessionState.EraseString(Key);
            File.WriteAllText(Path.Combine(output, "render-result.txt"),
                (pass ? "PASS" : "FAIL") + "\nframes=" + index + "\n" + error);
            EditorApplication.Exit(pass ? 0 : 1);
        }
    }
}
