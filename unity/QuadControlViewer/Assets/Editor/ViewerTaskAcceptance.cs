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
    public static class ViewerTaskAcceptance
    {
        private const string Key = "QuadControl.TaskAcceptance";
        private static string output, firstRun, selectedRun, lastRun;
        private static int stage, heldFrame;
        private static long lastSequence = -1, heldIndex;
        private static double started, changed, actionReady;
        private static Action pending;
        private static ViewerApp app;
        private static VisualElement ui;
        private static StreamWriter samples;
        private static readonly List<string> checks = new List<string>();
        private static readonly List<string> errors = new List<string>();
        private static readonly HashSet<string> phases = new HashSet<string>();
        private static bool firstWaypoint;
        [Serializable] private sealed class Sample
        {
            public string run_id, phase, playback_state, observation_source, world_sha256, task_sha256;
            public long state_index;
            public double sim_time_s;
            public double[] position_enu_m, attitude_wxyz;
            public Vector3 rendered_position;
            public Quaternion rendered_rotation;
            public int unity_frame_count, map_revision, tree_count, target_index, completed_count;
            public bool editable;
        }
        [Serializable] private sealed class Verdict
        { public string status, unity_version; public string[] checks, errors, phases; }
        static ViewerTaskAcceptance()
        {
            output = SessionState.GetString(Key, "");
            if (output == "") return;
            started = changed = EditorApplication.timeSinceStartup;
            samples = new StreamWriter(Path.Combine(output, "unity-task-samples.jsonl"), false);
            EditorApplication.update += Tick;
            Application.logMessageReceived += Log;
        }
        public static void Run()
        {
            var args = Environment.GetCommandLineArgs();
            int index = Array.IndexOf(args, "-quadTaskAcceptance");
            if (index < 0) throw new ArgumentException("Task evidence directory required");
            output = Path.GetFullPath(args[index + 1]);
            Directory.CreateDirectory(output);
            SessionState.SetString(Key, output);
            index = Array.IndexOf(args, "-quadLivePort");
            SessionState.SetInt(Key + ".Port", int.Parse(args[index + 1]));
            EditorSceneManager.OpenScene("Assets/Scenes/Viewer.unity");
            var view = EditorWindow.GetWindow(typeof(UnityEditor.Editor).Assembly.GetType("UnityEditor.GameView"));
            view.position = new Rect(50, 50, 1600, 900); view.Focus();
            EditorApplication.delayCall += EditorApplication.EnterPlaymode;
        }
        private static T Field<T>(string name) => (T)typeof(ViewerApp)
            .GetField(name, BindingFlags.Instance | BindingFlags.NonPublic).GetValue(app);
        private static void Require(bool value, string reason)
        { if (!value) throw new InvalidOperationException(reason); }
        private static void Pass(string reason) { checks.Add(reason); Debug.Log("TASK_UI_CHECK: " + reason); }
        private static void Click(string name)
        {
            var button = ui.Q<Button>(name);
            Require(button != null && button.enabledInHierarchy, "Disabled button " + name);
            button.Focus();
            using (var submit = NavigationSubmitEvent.GetPooled()) button.SendEvent(submit);
        }
        private static void Next() { stage++; changed = EditorApplication.timeSinceStartup; }
        private static void AfterCapture(Action action)
        { pending = action; actionReady = EditorApplication.timeSinceStartup + .3; }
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
            var body = Field<Transform>("aircraft");
            var world = Field<WorldDisplay>("worldDisplay");
            Require(frame.mission_task_valid && DisplayContract.ValidMissionTask(frame.mission_task), "Task contract missing");
            Require(frame.observation_source == "ESTIMATED", "Truth feedback prohibited");
            Require(world.Scene.forest.tree_count == 17 && world.LoadedSha == frame.world_sha256, "Forest identity mismatch");
            var task = frame.mission_task;
            samples.WriteLine(JsonUtility.ToJson(new Sample {
                run_id = frame.run_id, phase = frame.mission_state, playback_state = frame.playback_state,
                observation_source = frame.observation_source, world_sha256 = frame.world_sha256,
                task_sha256 = task.sha256, state_index = frame.state_index, sim_time_s = frame.sim_time_s,
                position_enu_m = frame.position_enu_m, attitude_wxyz = frame.attitude_wxyz,
                rendered_position = body.position, rendered_rotation = body.rotation,
                unity_frame_count = Time.frameCount, map_revision = world.Scene.map_revision,
                tree_count = world.Scene.forest.tree_count, target_index = task.target_index,
                completed_count = task.completed_count, editable = task.editable,
            }));
            lastRun = frame.run_id; lastSequence = frame.sequence;
        }
        private static void Tick()
        {
            try
            {
                if (EditorApplication.timeSinceStartup - started > 900) throw new TimeoutException("Task acceptance timed out");
                EditorApplication.QueuePlayerLoopUpdate();
                if (!EditorApplication.isPlaying) return;
                if (app == null) app = UnityEngine.Object.FindFirstObjectByType<ViewerApp>();
                if (app == null || (ui = Field<VisualElement>("ui")) == null) return;
                var frame = Field<DisplayFrame>("current");
                var connection = Field<ViewerConnection>("connection");
                bool live = frame != null && frame.mode == "LIVE_ESTIMATED_AUTONOMY";
                if (live)
                {
                    Record(frame);
                    Require(frame.playback_state != "FAILED", "Physical run failed: " + frame.run_reason);
                    if (frame.run_id == selectedRun && phases.Add(frame.mission_state))
                        Debug.Log("TASK_UI_PHASE: " + frame.mission_state + " @ " + frame.sim_time_s);
                }
                if (pending != null)
                {
                    if (EditorApplication.timeSinceStartup < actionReady) return;
                    var action = pending; pending = null; action();
                }
                if (stage == 0 && frame != null)
                {
                    ui.Q<TextField>("port").value = SessionState.GetInt(Key + ".Port", 5068).ToString();
                    Click("connect"); Next();
                }
                else if (stage == 1 && live && frame.mission_task.editable && EditorApplication.timeSinceStartup - changed > .4)
                {
                    Require(frame.state_index == 1 && frame.playback_state == "PAUSED", "First real commit must stay paused");
                    firstRun = frame.run_id;
                    ui.Q<TextField>("taskWaypoints").value = "99 0 2.5";
                    Next();
                }
                else if (stage == 2 && live && EditorApplication.timeSinceStartup - changed > .2)
                {
                    Require(!ui.Q<Button>("play").enabledInHierarchy, "Unapplied draft must block Play");
                    Click("applyMission"); Next();
                }
                else if (stage == 3 && connection.TaskReply.Contains("TASK_GEOFENCE"))
                {
                    Require(frame.run_id == firstRun && frame.state_index == 1 && frame.mission_task.editable, "Rejected upload changed run");
                    Pass("Server rejects finite out-of-geofence task; dirty draft blocks Play and run stays unchanged");
                    Capture("00-rejected", frame);
                    AfterCapture(() => { ui.Q<TextField>("taskWaypoints").value = "-4 0 2.5\n-5 0 2.5"; Click("applyMission"); });
                    Next();
                }
                else if (stage == 4 && live && frame.run_id != firstRun && !connection.TaskPending)
                {
                    var task = frame.mission_task;
                    Require(frame.state_index == 1 && frame.playback_state == "PAUSED" && task.editable, "Applied run must be fresh and paused");
                    Require(task.source == "OPERATOR_PRESTART" && task.waypoints.Length == 2, "Applied task missing");
                    Require(task.waypoints[0].position_enu_m[0] == -4 && task.waypoints[1].position_enu_m[0] == -5, "Waypoint order changed");
                    selectedRun = frame.run_id; phases.Add(frame.mission_state);
                    Pass("ACK followed by matching request in a new paused actual plant run applies ordered task");
                    Capture("01-applied", frame); AfterCapture(() => Click("play")); Next();
                }
                else if (stage == 5 && live && frame.sim_time_s > .15)
                {
                    Require(!frame.mission_task.editable && !ui.Q<Button>("applyMission").enabledInHierarchy, "Task must lock after Play");
                    Click("pause"); Next();
                }
                else if (stage == 6 && live && frame.playback_state == "PAUSED")
                {
                    heldIndex = frame.state_index; heldFrame = Time.frameCount;
                    // Deliberately bypass disabled UI: authority must also be enforced by Python.
                    connection.SendMission(new MissionTaskRequest { waypoints = new[] {
                        new MissionWaypoint { position_enu_m = new double[] { 5, 0, 2.5 } }
                    } }, frame.run_id, frame.mission_task.sha256);
                    Next();
                }
                else if (stage == 7 && connection.TaskReply.Contains("TASK_LOCKED") && EditorApplication.timeSinceStartup - changed > .6)
                {
                    Require(frame.run_id == selectedRun && frame.state_index == heldIndex && Time.frameCount > heldFrame + 2,
                        "Locked task rejection must preserve paused plant while Unity keeps updating");
                    Pass("Python rejects task replacement after first Play even when paused; actual UI also locks editing");
                    Capture("02-started-locked", frame); AfterCapture(() => Click("play")); Next();
                }
                else if (stage == 8 && live)
                {
                    if (!firstWaypoint && frame.mission_task.completed_count == 1)
                    {
                        Require(frame.mission_task.target_index == 1, "Second waypoint not selected in order");
                        firstWaypoint = true; Capture("03-first-waypoint", frame);
                    }
                    if (frame.playback_state == "COMPLETED")
                    {
                        Require(firstWaypoint && frame.mission_task.completed_count == 2, "Ordered goals not complete");
                        foreach (string phase in new[] { "READY", "TAKEOFF", "HOVER", "NAVIGATE", "LAND", "COMPLETED" })
                            Require(phases.Contains(phase), "Missing observed phase " + phase);
                        Pass("Both ordered goals reached with live progress, followed by certified landing and completion");
                        Capture("04-completed", frame); Next();
                    }
                }
                else if (stage == 9 && EditorApplication.timeSinceStartup - changed > .7) Finish(errors.Count == 0);
            }
            catch (Exception error) { errors.Add(error.ToString()); Finish(false); }
        }
        private static void Finish(bool passed)
        {
            EditorApplication.update -= Tick; Application.logMessageReceived -= Log;
            samples?.Dispose(); SessionState.EraseString(Key);
            File.WriteAllText(Path.Combine(output, "unity-task-verdict.json"), JsonUtility.ToJson(new Verdict {
                status = passed ? "PASS" : "FAIL", unity_version = Application.unityVersion,
                checks = checks.ToArray(), errors = errors.ToArray(), phases = new List<string>(phases).ToArray(),
            }, true));
            EditorApplication.Exit(passed ? 0 : 1);
        }
    }
}
