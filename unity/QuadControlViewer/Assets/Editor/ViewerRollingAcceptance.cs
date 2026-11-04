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
    [InitializeOnLoad]
    public static class ViewerRollingAcceptance
    {
        private const string Key = "QuadControl.RollingAcceptance";
        private static string output, firstRun, lastRun;
        private static int stage, heldFrame;
        private static bool capturedRolling;
        private static bool curved;
        private static AcceptanceVideoCapture video;
        private static long heldIndex, lastSequence = -1;
        private static double started, changed, actionReady;
        private static Action pendingAction;
        private static ViewerApp app;
        private static VisualElement ui;
        private static StreamWriter samples;
        private static readonly List<string> checks = new List<string>();
        private static readonly List<string> errors = new List<string>();
        private static readonly HashSet<string> phases = new HashSet<string>();

        [Serializable] private sealed class Sample
        {
            public string run_id, mode, phase, playback_state, observation_source, world_sha256;
            public long state_index;
            public double sim_time_s;
            public double[] position_enu_m, attitude_wxyz;
            public Vector3 rendered_position;
            public Quaternion rendered_rotation;
            public int unity_frame_count, map_revision, tree_count, rolling_attempts, rolling_commits;
            public int curve_commits, straight_commits;
            public bool following;
            public SelectedReferenceDisplay selected_reference;
            public Vector3[] rendered_reference;
            public Vector3 camera_position;
            public string rolling_status;
        }
        [Serializable] private sealed class Verdict
        { public string status, unity_version; public string[] checks, errors, phases; }

        static ViewerRollingAcceptance()
        {
            output = SessionState.GetString(Key, "");
            if (output == "") return;
            curved = SessionState.GetBool(Key + ".Curve", false);
            started = changed = EditorApplication.timeSinceStartup;
            samples = new StreamWriter(Path.Combine(output, "unity-live-samples.jsonl"), false);
            EditorApplication.update += Tick;
            Application.logMessageReceived += Log;
        }
        public static void Run()
        {
            var args = Environment.GetCommandLineArgs();
            int index = Array.IndexOf(args, "-quadLiveAcceptance");
            if (index < 0) throw new ArgumentException("Live evidence directory required");
            output = Path.GetFullPath(args[index + 1]);
            Directory.CreateDirectory(output);
            SessionState.SetString(Key, output);
            SessionState.SetBool(Key + ".Curve", Array.IndexOf(args, "-quadCurveAcceptance") >= 0);
            index = Array.IndexOf(args, "-quadLivePort");
            SessionState.SetInt(Key + ".Port", index >= 0 ? int.Parse(args[index + 1]) : 5068);
            EditorSceneManager.OpenScene("Assets/Scenes/Viewer.unity");
            var view = EditorWindow.GetWindow(typeof(UnityEditor.Editor).Assembly.GetType("UnityEditor.GameView"));
            view.position = new Rect(50, 50, 1600, 900); view.Focus();
            EditorApplication.delayCall += EditorApplication.EnterPlaymode;
        }
        private static T Field<T>(string name) => (T)typeof(ViewerApp)
            .GetField(name, BindingFlags.Instance | BindingFlags.NonPublic).GetValue(app);
        private static void Require(bool ok, string reason)
        { if (!ok) throw new InvalidOperationException(reason); }
        private static void Pass(string reason)
        { checks.Add(reason); Debug.Log("LIVE_UI_CHECK: " + reason); }
        private static void Click(string name)
        {
            var button = ui.Q<Button>(name);
            Require(button != null && button.enabledInHierarchy, "Disabled button " + name);
            button.Focus();
            using (var submit = NavigationSubmitEvent.GetPooled()) button.SendEvent(submit);
        }
        private static void Next() { stage++; changed = EditorApplication.timeSinceStartup; }
        private static void AfterCapture(Action action)
        { pendingAction = action; actionReady = EditorApplication.timeSinceStartup + .3; }
        private static void Capture(string name, DisplayFrame frame)
        {
            ScreenCapture.CaptureScreenshot(Path.Combine(output, name + ".png"));
            File.WriteAllText(Path.Combine(output, name + ".json"), JsonUtility.ToJson(frame, true));
        }
        private static void Log(string message, string stack, LogType type)
        {
            if (type == LogType.Error || type == LogType.Exception || type == LogType.Assert)
                errors.Add(message + "\n" + stack);
        }
        private static void Record(DisplayFrame frame)
        {
            if (frame.run_id == lastRun && frame.sequence == lastSequence) return;
            Require(frame.rolling_planner_valid && DisplayContract.ValidRolling(frame.rolling_planner), "Explicit rolling planner contract required");
            Require(frame.rolling_planner.Curved == curved, "Wrong live rolling mode");
            Require(!frame.mission_task.editable && !ui.Q<Button>("applyMission").enabledInHierarchy, "Rolling preset must disable custom tasks");
            var body = Field<Transform>("aircraft");
            var world = Field<WorldDisplay>("worldDisplay");
            double[] p = DisplayContract.Position(frame.position_enu_m);
            Require(Vector3.Distance(body.position, new Vector3((float)p[0], (float)p[1], (float)p[2])) < .001f,
                "Rendered position differs from committed Python state");
            Require(frame.observation_source == "ESTIMATED", "No truth feedback permitted");
            Require(world.Scene.forest.tree_count == 17 && world.LoadedSha == frame.world_sha256,
                "Live authoritative forest geometry mismatch");
            Require(ui.Q<Label>("mode").text.StartsWith("LIVE AUTONOMOUS FLIGHT"), "Live mode banner missing");
            Require(!ui.Q<Button>("rebuildMonitor").enabledInHierarchy, "Replay monitor command cannot control live flight");
            Vector3[] renderedReference = null;
            if (curved)
            {
                var line = Field<LineRenderer>("selectedTrajectory");
                renderedReference = new Vector3[line.positionCount];
                if (line.positionCount > 0) line.GetPositions(renderedReference);
                Require(ui.Q<Label>("rollingTitle").text.StartsWith("CURVE ROLLING"), "Curve label missing");
                Require((frame.rolling_planner.selected_reference?.points_enu_m?.Length ?? 0)
                    == 3 * line.positionCount, "Selected path not rendered");
            }
            samples.WriteLine(JsonUtility.ToJson(new Sample {
                run_id = frame.run_id, mode = frame.mode, phase = frame.mission_state,
                playback_state = frame.playback_state, observation_source = frame.observation_source,
                state_index = frame.state_index, sim_time_s = frame.sim_time_s,
                position_enu_m = frame.position_enu_m, attitude_wxyz = frame.attitude_wxyz,
                rendered_position = body.position, rendered_rotation = body.rotation,
                unity_frame_count = Time.frameCount, world_sha256 = world.LoadedSha,
                rolling_attempts = frame.rolling_planner.attempts, rolling_commits = frame.rolling_planner.commits,
                rolling_status = frame.rolling_planner.status,
                curve_commits = frame.rolling_planner.curve_commits,
                straight_commits = frame.rolling_planner.straight_commits,
                selected_reference = frame.rolling_planner.selected_reference,
                rendered_reference = renderedReference,
                following = Field<bool>("following"),
                camera_position = Field<Camera>("viewCamera").transform.position,
                map_revision = world.Scene.map_revision, tree_count = world.Scene.forest.tree_count,
            }));
            lastRun = frame.run_id; lastSequence = frame.sequence;
        }
        private static void Tick()
        {
            try
            {
                if (EditorApplication.timeSinceStartup - started > 1200)
                    throw new TimeoutException("Live forest UI acceptance timed out");
                EditorApplication.QueuePlayerLoopUpdate();
                if (!EditorApplication.isPlaying) return;
                if (app == null) app = UnityEngine.Object.FindFirstObjectByType<ViewerApp>();
                if (app == null || (ui = Field<VisualElement>("ui")) == null) return;
                var frame = Field<DisplayFrame>("current");
                bool live = frame != null && frame.mode == "LIVE_ESTIMATED_AUTONOMY";
                if (live)
                {
                    Record(frame);
                    Require(frame.playback_state != "FAILED", "Physical flight failed: " + frame.run_reason);
                }
                if (pendingAction != null)
                {
                    if (EditorApplication.timeSinceStartup < actionReady) return;
                    var action = pendingAction; pendingAction = null; action();
                }
                if (stage == 0 && frame != null)
                {
                    ui.Q<TextField>("port").value = SessionState.GetInt(Key + ".Port", 5068).ToString();
                    Click("connect"); Next();
                }
                else if (stage == 1 && live)
                {
                    Require(frame.playback_state == "PAUSED" && frame.state_index == 1,
                        "Initial preview must be the first real paused plant commit");
                    firstRun = frame.run_id;
                    Pass("Real estimated first commit shown paused in authoritative 17-tree forest");
                    Field<ViewerConnection>("connection").SendMission(new MissionTaskRequest { waypoints = new[] {
                        new MissionWaypoint { position_enu_m = new double[] { 5, 0, 2.5 } }
                    } }, frame.run_id, frame.mission_task.sha256);
                    stage = 90; changed = EditorApplication.timeSinceStartup;
                }
                else if (stage == 90 && Field<ViewerConnection>("connection").TaskReply.Contains("TASK_LOCKED"))
                {
                    Require(frame.run_id == firstRun && frame.state_index == 1, "Preset rejection must preserve fresh run");
                    Pass("Python rejects custom task even before first Play in preset-only rolling mode");
                    Capture("00-first-commit", frame); AfterCapture(() => Click("play"));
                    stage = 2; changed = EditorApplication.timeSinceStartup;
                }
                else if (stage == 2 && live && frame.sim_time_s > .15)
                { Click("pause"); Next(); }
                else if (stage == 3 && live && frame.playback_state == "PAUSED")
                {
                    heldIndex = frame.state_index; heldFrame = Time.frameCount;
                    Capture("01-paused", frame); Next();
                }
                else if (stage == 4 && EditorApplication.timeSinceStartup - changed > .6)
                {
                    Require(frame.state_index == heldIndex && Time.frameCount > heldFrame + 2,
                        "Simulation time/pose must hold while Unity frames and heartbeats advance");
                    Pass("Actual Pause holds committed state and sensor clock while UI continues");
                    Click("reset"); Next();
                }
                else if (stage == 5 && live && frame.run_id != firstRun)
                {
                    Require(frame.playback_state == "PAUSED" && frame.state_index == 1,
                        "Reset must create a fresh paused physical run");
                    Pass("Reset creates a new run identity and a new paused physical/estimator instance");
                    Capture("02-new-run", frame); AfterCapture(() => {
                        if (!Field<bool>("following")) Click("camera");
                        Click("play");
                    }); Next();
                }
                else if (stage == 6 && live)
                {
                    if (curved && video == null && frame.sim_time_s >= 46 && frame.sim_time_s < 47)
                    {
                        video = app.gameObject.AddComponent<AcceptanceVideoCapture>();
                        video.Begin(output, () => Field<DisplayFrame>("current"), .06);
                    }
                    if (curved && video != null && frame.sim_time_s >= 56) video.Finish();
                    bool selectedJoin = curved ? frame.rolling_planner.status == "CURVE_SEGMENT"
                        : frame.rolling_planner.commits > 0;
                    if (!capturedRolling && selectedJoin)
                    {
                        Require(Field<bool>("following"), "Follow camera inactive during selected join");
                        capturedRolling = true;
                        Capture(curved ? "04-curve-follow-camera" : "04-rolling-follow-camera", frame);
                        Pass("Actual live rolling commit displayed with authoritative progress");
                    }
                    if (phases.Add(frame.mission_state))
                    {
                        Capture("phase-" + frame.mission_state, frame);
                        Debug.Log("LIVE_UI_PHASE: " + frame.mission_state + " @ " + frame.sim_time_s);
                    }
                    if (frame.playback_state == "COMPLETED")
                    {
                        Require(capturedRolling && (curved
                            ? frame.rolling_planner.curve_commits == 4 && frame.rolling_planner.straight_commits == 7
                            : frame.rolling_planner.commits == 9), "Frozen rolling primary progress mismatch");
                        foreach (string phase in new[] { "READY", "TAKEOFF", "HOVER", "NAVIGATE", "LAND", "COMPLETED" })
                            Require(phases.Contains(phase), "Missing observed mission phase " + phase);
                        Pass("Fresh live mission displays takeoff, sensor-map navigation, landing and completion");
                        Capture("03-completed", frame); Next();
                    }
                }
                else if (stage == 7 && EditorApplication.timeSinceStartup - changed > .7)
                    Finish(errors.Count == 0);
            }
            catch (Exception error) { errors.Add(error.ToString()); Finish(false); }
        }
        private static void Finish(bool passed)
        {
            EditorApplication.update -= Tick;
            Application.logMessageReceived -= Log;
            samples?.Dispose();
            SessionState.EraseString(Key);
            File.WriteAllText(Path.Combine(output, "unity-live-verdict.json"), JsonUtility.ToJson(new Verdict {
                status = passed ? "PASS" : "FAIL", unity_version = Application.unityVersion,
                checks = checks.ToArray(), errors = errors.ToArray(), phases = new List<string>(phases).ToArray(),
            }, true));
            EditorApplication.Exit(passed ? 0 : 1);
        }
    }
}
