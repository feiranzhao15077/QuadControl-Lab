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
    public static class ViewerMonitorAcceptance
    {
        private const string Key = "QuadControl.MonitorAcceptance";
        private static string output;
        private static int stage, initialFrame;
        private static double started, changed;
        private static ViewerApp app;
        private static VisualElement ui;
        private static readonly List<string> checks = new List<string>();
        private static readonly List<string> errors = new List<string>();
        private static Vector3 heldPosition;
        private static Action afterCapture;
        private static double captureReady;

        [Serializable] private sealed class Evidence
        {
            public string phase, status, record, window, rebuild, hint;
            public bool button_enabled;
            public int unity_frame_count;
            public DisplayFrame source;
            public Vector3 rendered_position;
        }
        [Serializable] private sealed class Verdict
        {
            public string status, unity_version;
            public string[] checks, errors;
        }

        static ViewerMonitorAcceptance()
        {
            output = SessionState.GetString(Key, "");
            if (output == "") return;
            started = changed = EditorApplication.timeSinceStartup;
            EditorApplication.update += Tick;
            Application.logMessageReceived += Log;
        }

        public static void Run()
        {
            string[] args = Environment.GetCommandLineArgs();
            int index = Array.IndexOf(args, "-quadMonitorAcceptance");
            if (index < 0) throw new ArgumentException("Monitor evidence directory required");
            output = Path.GetFullPath(args[index + 1]);
            Directory.CreateDirectory(output);
            SessionState.SetString(Key, output);
            index = Array.IndexOf(args, "-quadMonitorPort");
            SessionState.SetInt(Key + ".Port", index >= 0 ? int.Parse(args[index + 1]) : 5067);
            EditorSceneManager.OpenScene("Assets/Scenes/Viewer.unity");
            var view = EditorWindow.GetWindow(typeof(UnityEditor.Editor).Assembly.GetType("UnityEditor.GameView"));
            view.position = new Rect(50, 50, 1600, 900);
            view.Focus();
            EditorApplication.delayCall += EditorApplication.EnterPlaymode;
        }

        private static T Field<T>(string name) => (T)typeof(ViewerApp)
            .GetField(name, BindingFlags.Instance | BindingFlags.NonPublic).GetValue(app);
        private static void Require(bool ok, string message)
        { if (!ok) throw new InvalidOperationException(message); }
        private static void Pass(string message) { checks.Add(message); Debug.Log("MONITOR_UI_CHECK: " + message); }
        private static void Click(string name)
        {
            Button button = ui.Q<Button>(name);
            Require(button != null && button.enabledInHierarchy, "Button unavailable: " + name);
            button.Focus();
            using (var submit = NavigationSubmitEvent.GetPooled()) button.SendEvent(submit);
        }
        private static void Capture(string phase)
        {
            ScreenCapture.CaptureScreenshot(Path.Combine(output, phase + ".png"));
            File.WriteAllText(Path.Combine(output, phase + ".json"), JsonUtility.ToJson(new Evidence {
                phase = phase, source = Field<DisplayFrame>("current"),
                status = ui.Q<Label>("monitorStatus").text,
                record = ui.Q<Label>("monitorRecord").text,
                window = ui.Q<Label>("monitorWindow").text,
                rebuild = ui.Q<Label>("monitorRebuild").text,
                hint = ui.Q<Label>("monitorHint").text,
                button_enabled = ui.Q<Button>("rebuildMonitor").enabledInHierarchy,
                unity_frame_count = Time.frameCount,
                rendered_position = Field<Transform>("aircraft").position,
            }, true));
        }
        private static void Next() { stage++; changed = EditorApplication.timeSinceStartup; }
        private static void AfterCapture(Action action)
        {
            // ScreenCapture writes at frame end. Keep the captured UI state stable first.
            afterCapture = action;
            captureReady = EditorApplication.timeSinceStartup + .25;
        }
        private static void Log(string message, string stack, LogType type)
        {
            if (type == LogType.Error || type == LogType.Exception || type == LogType.Assert)
                errors.Add(message + "\n" + stack);
        }
        private static void Tick()
        {
            try
            {
                if (EditorApplication.timeSinceStartup - started > 200) throw new TimeoutException("Monitor UI acceptance timed out");
                EditorApplication.QueuePlayerLoopUpdate();
                if (afterCapture != null)
                {
                    if (EditorApplication.timeSinceStartup < captureReady) return;
                    var action = afterCapture; afterCapture = null; action();
                }
                if (!EditorApplication.isPlaying) return;
                if (app == null) app = UnityEngine.Object.FindFirstObjectByType<ViewerApp>();
                if (app == null) return;
                ui = Field<VisualElement>("ui");
                if (ui == null) return;
                var frame = Field<DisplayFrame>("current");
                var m = frame != null && frame.heading_monitor_valid ? frame.heading_monitor : null;
                if (frame != null && frame.playback_state == "COMPLETED" && stage > 1 && stage < 6)
                    throw new InvalidOperationException("Recording ended before monitor UI stage " + stage + "; status=" + m?.status);
                if (stage == 0 && frame != null)
                {
                    Require(!ui.Q<Button>("rebuildMonitor").enabledInHierarchy, "Offline button must be disabled");
                    Pass("Offline/no-monitor rebuild control is disabled");
                    initialFrame = Time.frameCount;
                    Capture("00-offline");
                    ui.Q<TextField>("port").value = SessionState.GetInt(Key + ".Port", 5067).ToString();
                    AfterCapture(() => Click("connect")); Next();
                }
                else if (stage == 1 && m != null && m.operation_mode == "SENSOR_RECOMPUTE")
                {
                    Require(frame.playback_state == "PAUSED", "Source starts paused");
                    Require(!ui.Q<Button>("rebuildMonitor").enabledInHierarchy, "Paused control disabled");
                    Pass("Connected mode explicitly identifies recorded-sensor recomputation");
                    Click("play"); Next();
                }
                else if (stage == 2 && m != null && m.available && frame.sim_time_s > 21)
                {
                    Require(Time.frameCount > initialFrame + 10, "Player frames must advance");
                    Require(!ui.Q<Button>("rebuildMonitor").enabledInHierarchy, "Healthy record cannot be rebuilt");
                    Pass("Live player frames advance and available monitor state is displayed");
                    Capture("01-available"); Next();
                }
                else if (stage == 3 && m != null && m.latched && m.rebuild_allowed)
                {
                    Require(frame.sim_time_s > 62, "Position loss precedes rebuild offer");
                    Require(ui.Q<Button>("rebuildMonitor").enabledInHierarchy, "Eligible request control enabled");
                    Pass("Returned position offers explicit action without automatic restart");
                    Capture("02-position-loss"); AfterCapture(() => Click("rebuildMonitor")); Next();
                }
                else if (stage == 4 && m != null && m.rebuild_phase == "WARMUP")
                {
                    Require(!m.available && m.record_id != "INITIAL", "New record must remain unavailable");
                    Require(!ui.Q<Button>("rebuildMonitor").enabledInHierarchy, "No repeated request during warmup");
                    Pass("Real UI click queues a request and owner starts a separate fresh record");
                    Capture("03-new-record-warmup"); Next();
                }
                else if (stage == 5 && m != null && m.rebuild_phase == "VALIDATED" && m.available)
                {
                    Require(m.window_start_s >= m.record_origin_s - 1e-9 && m.window_end_s >= m.record_origin_s + m.window_s - 1e-9, "Only complete post-fence data can validate");
                    Require(!ui.Q<Button>("rebuildMonitor").enabledInHierarchy, "Successful session budget is exhausted");
                    double[] p = DisplayContract.Position(frame.position_enu_m);
                    Require(Vector3.Distance(Field<Transform>("aircraft").position, new Vector3((float)p[0], (float)p[1], (float)p[2])) < .001f, "Rendered body remains committed recorded pose");
                    Pass("Fresh sensor-only window validates; body still matches recorded plant pose");
                    Capture("04-fresh-record-validated");
                    heldPosition = Field<Transform>("aircraft").position;
                    AfterCapture(() => {
                        heldPosition = Field<Transform>("aircraft").position;
                        Field<ViewerConnection>("connection").Dispose();
                        changed = EditorApplication.timeSinceStartup;
                    }); Next();
                }
                else if (stage == 6 && EditorApplication.timeSinceStartup - changed > .6)
                {
                    Require(!ui.Q<Button>("rebuildMonitor").enabledInHierarchy, "Disconnected action disabled");
                    Require(ui.Q<Label>("monitorStatus").text.Contains("stale"), "Disconnected monitor cannot stay green");
                    Require(Vector3.Distance(heldPosition, Field<Transform>("aircraft").position) < 1e-6, "Disconnected pose held");
                    Pass("Disconnected monitor is marked stale and cannot issue requests");
                    Capture("05-disconnected"); Next();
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
            SessionState.EraseString(Key);
            File.WriteAllText(Path.Combine(output, "unity-monitor-verdict.json"), JsonUtility.ToJson(new Verdict {
                status = passed ? "PASS" : "FAIL", unity_version = Application.unityVersion,
                checks = checks.ToArray(), errors = errors.ToArray(),
            }, true));
            EditorApplication.Exit(passed ? 0 : 1);
        }
    }
}
