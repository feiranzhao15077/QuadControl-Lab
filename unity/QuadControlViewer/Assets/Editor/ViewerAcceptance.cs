using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.UIElements;

namespace QuadControl.Viewer.Editor
{
    // Editor-only integration probe. Exercises the real scene, controls and TCP client.
    [InitializeOnLoad]
    public static class ViewerAcceptance
    {
        private const string Key = "QuadControl.Acceptance";
        private static string output;
        private static double started, changed;
        private static int stage;
        private static long heldIndex;
        private static string heldRun;
        private static Vector3 heldPosition;
        private static Quaternion heldRotation;
        private static ViewerApp app;
        private static VisualElement ui;
        private static StreamWriter samples;
        private static readonly List<string> checks = new List<string>();
        private static readonly List<string> errors = new List<string>();
        private static long lastSequence = -1;
        private static string lastRun;
        private static bool navigation, estimated, knownMap, completeMission, failedMission;
        private static bool forestFlightCaptured;
        private static int forestProbe;
        private static readonly HashSet<string> patrolCaptures = new HashSet<string>();
        private static bool recordVideo;
        private static AcceptanceVideoCapture video;

        [Serializable] private sealed class Snapshot
        {
            public string phase, status;
            public DisplayFrame source;
            public float[] rendered_position, rendered_rotation;
            public string world_sha256;
            public WorldBoxSnapshot[] world_boxes;
            public Vector3[] rendered_path;
            public Vector3[] rendered_observed;
            public bool debug_visible;
            public ForestSnapshot forest;
            public PatrolScene patrol;
            public string source_text;
        }
        [Serializable] private sealed class Verdict
        {
            public string status, unity_version;
            public string[] checks, errors;
        }

        static ViewerAcceptance()
        {
            if (SessionState.GetString(Key, "") != "")
            {
                output = SessionState.GetString(Key, "");
                navigation = SessionState.GetBool(Key + ".Navigation", false);
                estimated = SessionState.GetBool(Key + ".Estimated", false);
                knownMap = SessionState.GetBool(Key + ".KnownMap", false);
                completeMission = SessionState.GetBool(Key + ".CompleteMission", false);
                failedMission = SessionState.GetBool(Key + ".FailedMission", false);
                recordVideo = SessionState.GetBool(Key + ".RecordVideo", false);
                started = changed = EditorApplication.timeSinceStartup;
                EditorApplication.update += Tick;
                Application.logMessageReceived += Log;
            }
        }

        public static void Run()
        {
            string[] args = Environment.GetCommandLineArgs();
            int index = Array.IndexOf(args, "-quadAcceptance");
            if (index < 0) throw new ArgumentException("-quadAcceptance directory required");
            output = Path.GetFullPath(args[index + 1]);
            Directory.CreateDirectory(output);
            SessionState.SetString(Key, output);
            SessionState.SetBool(Key + ".Navigation", Array.IndexOf(args, "-quadNavigation") >= 0);
            SessionState.SetBool(Key + ".Estimated", Array.IndexOf(args, "-quadEstimated") >= 0);
            SessionState.SetBool(Key + ".KnownMap", Array.IndexOf(args, "-quadKnownMap") >= 0);
            SessionState.SetBool(Key + ".CompleteMission", Array.IndexOf(args, "-quadCompleteMission") >= 0
                || Array.IndexOf(args, "-quadFailedMission") >= 0);
            SessionState.SetBool(Key + ".FailedMission", Array.IndexOf(args, "-quadFailedMission") >= 0);
            SessionState.SetBool(Key + ".RecordVideo", Array.IndexOf(args, "-quadVideo") >= 0);
            ViewerBuild.InitializeProject();
            EditorSceneManager.OpenScene("Assets/Scenes/Viewer.unity");
            var gameView = EditorWindow.GetWindow(typeof(UnityEditor.Editor).Assembly.GetType("UnityEditor.GameView"));
            gameView.position = new Rect(50, 50, 1600, 820);
            gameView.Focus();
            // Let the Editor's startup callbacks create the default Search index before
            // entering Play Mode; Unity defers that setup while play is already pending.
            EditorApplication.delayCall += () =>
                EditorApplication.delayCall += EditorApplication.EnterPlaymode;
        }

        private static T Field<T>(string name) => (T)typeof(ViewerApp)
            .GetField(name, BindingFlags.Instance | BindingFlags.NonPublic).GetValue(app);
        private static DisplayFrame Current => Field<DisplayFrame>("current");
        private static Transform Aircraft => Field<Transform>("aircraft");
        private static string Status => ui.Q<Label>("status").text;
        private static void Require(bool condition, string message)
        { if (!condition) throw new InvalidOperationException(message); }
        private static void Pass(string message) { checks.Add(message); Debug.Log("VIEWER_CHECK: " + message); }
        private static void Next() { stage++; changed = EditorApplication.timeSinceStartup; }
        private static void Click(string name)
        {
            Button button = ui.Q<Button>(name);
            Require(button != null && button.panel != null, "Button not attached: " + name);
            button.Focus();
            using (var submit = NavigationSubmitEvent.GetPooled()) button.SendEvent(submit);
        }
        private static void Capture(string name)
        { ScreenCapture.CaptureScreenshot(Path.Combine(output, name + ".png")); }
        private static void Log(string message, string stack, LogType type)
        {
            if (type == LogType.Error || type == LogType.Exception || type == LogType.Assert)
                errors.Add(message + "\n" + stack);
        }
        private static void Record(string phase, bool force = false)
        {
            DisplayFrame frame = Current;
            if (!force && frame.run_id == lastRun && frame.sequence == lastSequence) return;
            lastRun = frame.run_id; lastSequence = frame.sequence;
            Vector3 p = Aircraft.position; Quaternion q = Aircraft.rotation;
            WorldDisplay world = Field<WorldDisplay>("worldDisplay");
            samples.WriteLine(JsonUtility.ToJson(new Snapshot {
                phase = phase, status = Status, source = frame,
                rendered_position = new[] { p.x, p.y, p.z },
                rendered_rotation = new[] { q.x, q.y, q.z, q.w },
                world_sha256 = world.LoadedSha, world_boxes = world.SnapshotBoxes(),
                rendered_path = world.SnapshotPath(), rendered_observed = world.SnapshotObserved(),
                debug_visible = world.DebugVisible, forest = world.SnapshotForest(),
                patrol = world.Scene?.patrol, source_text = ui.Q<Label>("source").text
            }));
            samples.Flush();
        }

        private static void Tick()
        {
            try
            {
                double now = EditorApplication.timeSinceStartup;
                Require(now - started < (completeMission ? 500 : knownMap ? 150 : 100), "Runtime acceptance timed out at stage " + stage);
                if (!EditorApplication.isPlaying || EditorApplication.isCompiling) return;
                if (app == null) app = UnityEngine.Object.FindFirstObjectByType<ViewerApp>();
                if (app == null) return;
                ui = Field<VisualElement>("ui");
                if (ui == null || Current == null) return;
                if (samples == null) samples = new StreamWriter(Path.Combine(output, "unity-samples.jsonl"), false);
                Record(stage < 5 ? "offline" : "live");
                PatrolScene patrol = Field<WorldDisplay>("worldDisplay").Scene?.patrol;
                if (stage == 6 && patrol != null
                    && (patrol.phase == "INSPECTION_DWELL" || patrol.phase == "RETURN_HOME")
                    && patrolCaptures.Add(patrol.target_id))
                    Capture("patrol-" + patrol.target_id);
                double elapsed = now - changed;
                switch (stage)
                {
                    case 0:
                        if (elapsed < 2) return;
                        Require(ui.Q<Button>("play").worldBound.width > 0, "UXML layout missing");
                        Require(ui.Q<Button>("play").worldBound.yMax <= ui.Q<Button>("connect").worldBound.yMin,
                            "Control rows overlap");
                        Require(ui.Q<Button>("connect").worldBound.yMax <= ui.Q<Button>("offline").worldBound.yMin,
                            "Connection and replay rows overlap");
                        Require(UnityEngine.Object.FindObjectsByType<Rigidbody>(FindObjectsSortMode.None).Length == 0,
                            "Viewer must not simulate a Rigidbody");
                        Require(UnityEngine.Object.FindObjectsByType<Collider>(FindObjectsSortMode.None).Length == 0,
                            "Viewer must not contain physics colliders");
                        Require(Status == "PAUSED", "Offline start must pause");
                        heldIndex = Current.state_index;
                        Capture("offline-initial"); Next(); break;
                    case 1:
                        if (elapsed < .35) return;
                        Require(Current.state_index == heldIndex, "Paused offline time advanced");
                        Pass("offline starts paused; UXML and world initialized without physics");
                        Click("play"); Next(); break;
                    case 2:
                        if (elapsed < 1) return;
                        Require(Current.state_index > heldIndex, "Play button did not advance replay");
                        Click("pause"); heldIndex = Current.state_index;
                        Capture("offline-replay"); Next(); break;
                    case 3:
                        if (elapsed < .35) return;
                        Require(Current.state_index == heldIndex && Status == "PAUSED", "Offline pause failed");
                        heldRun = Current.run_id; Click("reset"); Next(); break;
                    case 4:
                        Require(Current.run_id != heldRun && !Field<bool>("playing"), "Offline reset failed");
                        Pass("offline play, pause and new-run reset buttons");
                        // Test every actual bundled record through JsonUtility and Unity Transform.
                        TextAsset asset = Resources.Load<TextAsset>("Viewer/DefaultReplay");
                        typeof(ViewerApp).GetField("frameGate", BindingFlags.Instance | BindingFlags.NonPublic)
                            .SetValue(app, new FrameGate());
                        foreach (string line in asset.text.Split('\n'))
                        {
                            if (string.IsNullOrWhiteSpace(line)) continue;
                            DisplayFrame frame = JsonUtility.FromJson<DisplayFrame>(line);
                            typeof(ViewerApp).GetMethod("Display", BindingFlags.Instance | BindingFlags.NonPublic)
                                .Invoke(app, new object[] { frame });
                            Record("record-fixture", true);
                        }
                        Pass("bundled records deserialized and applied to actual Unity Transform");
                        string[] args = Environment.GetCommandLineArgs();
                        ui.Q<TextField>("port").value = args[Array.IndexOf(args, "-quadPort") + 1];
                        Click("connect"); Next(); break;
                    case 5:
                        if (navigation ? string.IsNullOrEmpty(Current.scenario_id)
                            : Current.mode != "LIVE_TRUTH_BENCHMARK") return;
                        Require(Current.playback_state == "PAUSED" && Current.state_index == (navigation ? 1 : 0),
                            "Live source must start paused at state zero");
                        if (recordVideo && video == null)
                        {
                            video = app.gameObject.AddComponent<AcceptanceVideoCapture>();
                            video.Begin(output, () => Current);
                        }
                        heldRun = Current.run_id; Click("play"); Next(); break;
                    case 6:
                        if (!forestFlightCaptured && Field<WorldDisplay>("worldDisplay").Scene?.forest != null
                            && Current.sim_time_s >= (failedMission ? 20 : 70))
                        { Capture("forest-flight"); forestFlightCaptured = true; }
                        if (completeMission ? Current.mission_state != (failedMission ? "FAILED" : "COMPLETED")
                            : Current.sim_time_s < (knownMap ? 90 : navigation ? 25 : 1)) return;
                        Require(Current.run_id == heldRun, "Unexpected live run replacement");
                        Require(Current.observation_source == (estimated ? "ESTIMATED" : "IDEAL_BENCHMARK"),
                            "Unexpected controller feedback source");
                        if (knownMap)
                        {
                            WorldDisplay world = Field<WorldDisplay>("worldDisplay");
                            Require(!string.IsNullOrEmpty(Current.world_sha256)
                                && world.LoadedSha == Current.world_sha256
                                && world.SnapshotBoxes().Length == world.Scene.obstacles.Length
                                && world.Scene.planned_path.Length >= (failedMission ? 1 : 2)
                                && world.SnapshotPath().Length == (world.DebugVisible ? world.Scene.planned_path.Length : 0),
                                "Authoritative world geometry/path not rendered");
                            Require(UnityEngine.Object.FindObjectsByType<Rigidbody>(FindObjectsSortMode.None).Length == 0
                                && UnityEngine.Object.FindObjectsByType<Collider>(FindObjectsSortMode.None).Length == 0,
                                "Known-map viewer must not simulate collision physics");
                            Pass("hashed authoritative boxes and collision-checked path rendered without physics");
                        }
                        Capture("live-running"); Click("pause"); Next(); break;
                    case 7:
                        if (Current.playback_state != "PAUSED"
                            && !(completeMission && Current.playback_state == "COMPLETED")) return;
                        if (video != null) video.Finish();
                        WorldDisplay forestWorld = Field<WorldDisplay>("worldDisplay");
                        if (forestWorld.Scene?.forest != null && forestProbe < 5)
                        {
                            if (forestProbe == 0)
                            {
                                if (elapsed < .5) return;
                                heldIndex = Current.state_index;
                                Require(!forestWorld.DebugVisible, "Forest must start with natural view");
                                Capture(failedMission ? "forest-stopped" : "forest-completed");
                                forestProbe = 1; changed = now; return;
                            }
                            if (forestProbe == 1)
                            {
                                if (elapsed < .2) return;
                                Click("layers"); Require(forestWorld.DebugVisible, "Audit layers did not enable");
                                Record("forest-audit", true); forestProbe = 2; changed = now; return;
                            }
                            if (forestProbe == 2)
                            {
                                if (elapsed < 1.4) return;
                                Capture("forest-audit"); forestProbe = 3; changed = now; return;
                            }
                            if (forestProbe == 3)
                            {
                                if (elapsed < .2) return;
                                Click("layers");
                                Require(!forestWorld.DebugVisible, "Natural view did not restore");
                                Record("forest-natural", true); forestProbe = 4; changed = now; return;
                            }
                            if (elapsed < .2) return;
                            Require(Current.state_index == heldIndex, "Display layers advanced the source state");
                            forestProbe = 5;
                            Pass("forest natural/audit layers toggle without changing committed pose or source time");
                        }
                        heldIndex = Current.state_index; Next(); break;
                    case 8:
                        if (elapsed < .4) return;
                        Require(Current.state_index == heldIndex, "Live paused state advanced");
                        Require(Field<ViewerConnection>("connection").LastReply == "Command accepted",
                            "Unity command not acknowledged by Python");
                        Pass(navigation ? (estimated ? "estimated-feedback" : "truth") + " navigation replay from formal plant; acknowledged controls hold source time"
                            : "real Python live stream; play and acknowledged pause hold simulation state");
                        heldRun = Current.run_id; Click("reset"); Next(); break;
                    case 9:
                        if (Current.run_id == heldRun) return;
                        Require(Current.playback_state == "PAUSED" && Current.state_index == (navigation ? 1 : 0),
                            "Live reset must replace run and restart paused");
                        Require(Field<LineRenderer>("trajectory").positionCount <= 1, "Reset retained old trail");
                        Pass("live reset replaces run identity and clears old trail");
                        heldIndex = Current.state_index; heldPosition = Aircraft.position; heldRotation = Aircraft.rotation;
                        File.WriteAllText(Path.Combine(output, "stall.request"), "drop downstream frames only");
                        Next(); break;
                    case 10:
                        if (!Status.StartsWith("STALE")) return;
                        Require(Current.state_index == heldIndex && Aircraft.position == heldPosition
                            && Aircraft.rotation == heldRotation, "Stale source extrapolated pose");
                        Record("stale", true); Pass("stale telemetry is labeled and pose is held");
                        File.WriteAllText(Path.Combine(output, "disconnect.request"), "close test relay");
                        Next(); break;
                    case 11:
                        if (!Status.StartsWith("DISCONNECTED")) return;
                        if (elapsed < .35) return;
                        Require(Current.state_index == heldIndex && Aircraft.position == heldPosition
                            && Aircraft.rotation == heldRotation, "Disconnected source extrapolated pose");
                        Record("disconnected", true); Capture("live-disconnected");
                        Pass("disconnect is labeled and last committed pose is held"); Next(); break;
                    case 12:
                        if (elapsed < 1) return;
                        Require(errors.Count == 0, "Unity runtime logged errors");
                        Finish(true); break;
                }
            }
            catch (Exception error) { errors.Add(error.ToString()); Finish(false); }
        }

        private static void Finish(bool passed)
        {
            EditorApplication.update -= Tick;
            Application.logMessageReceived -= Log;
            SessionState.EraseString(Key);
            samples?.Dispose();
            File.WriteAllText(Path.Combine(output, "unity-verdict.json"), JsonUtility.ToJson(new Verdict {
                status = passed ? "PASS" : "FAIL", unity_version = Application.unityVersion,
                checks = checks.ToArray(), errors = errors.ToArray()
            }, true));
            Debug.Log("QUADCONTROL_VIEWER_RUNTIME_" + (passed ? "PASS" : "FAIL"));
            EditorApplication.Exit(passed ? 0 : 1);
        }
    }
}
