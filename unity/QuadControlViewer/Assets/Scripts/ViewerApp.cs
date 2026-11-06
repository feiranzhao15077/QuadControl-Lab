using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;
using UnityEngine.UIElements;

namespace QuadControl.Viewer
{
    public sealed class ViewerApp : MonoBehaviour
    {
        private readonly ViewerConnection connection = new ViewerConnection();
        private readonly List<DisplayFrame> recording = new List<DisplayFrame>();
        private readonly List<Vector3> trail = new List<Vector3>();
        private FrameGate frameGate = new FrameGate();
        private readonly WorldDisplay worldDisplay = new WorldDisplay();
        private VisualElement ui;
        private Transform aircraft;
        private Camera viewCamera;
        private LineRenderer trajectory;
        private LineRenderer selectedTrajectory;
        private Vector3 followDirection = Vector3.right;
        private DisplayFrame current;
        private bool online, playing, following = true;
        private double playhead, lastReceive;
        private int replayIndex;
        private long lastTrailIndex = -1;
        private string localRun;
        private GameObject referenceGrid;
        private bool taskDraftDirty;
        private string taskShownRun, taskShownSha, taskLocalError = "";

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        private static void Bootstrap()
        {
            if (FindFirstObjectByType<ViewerApp>() == null)
                new GameObject("QuadControl Viewer").AddComponent<ViewerApp>();
        }

        private void Start()
        {
            Application.runInBackground = true;
            Application.targetFrameRate = 60;
            var settings = ScriptableObject.CreateInstance<PanelSettings>();
            settings.scaleMode = PanelScaleMode.ScaleWithScreenSize;
            settings.referenceResolution = new Vector2Int(1600, 900);
            settings.themeStyleSheet = Resources.Load<ThemeStyleSheet>("Viewer/ViewerTheme");
            UIDocument document = gameObject.AddComponent<UIDocument>();
            document.panelSettings = settings;
            document.visualTreeAsset = Resources.Load<VisualTreeAsset>("Viewer/Viewer");
            ui = document.rootVisualElement;
            ui.Q<Button>("play").clicked += () => Control("play");
            ui.Q<Button>("pause").clicked += () => Control("pause");
            ui.Q<Button>("reset").clicked += () => Control("reset");
            ui.Q<Button>("offline").clicked += LoadRecording;
            ui.Q<Button>("camera").clicked += () => following = !following;
            ui.Q<Button>("connect").clicked += Connect;
            ui.Q<Button>("layers").clicked += () => worldDisplay.SetDebugVisible(!worldDisplay.DebugVisible);
            ui.Q<Button>("rebuildMonitor").clicked += RequestMonitorRebuild;
            ui.Q<Button>("rebuildMonitor").SetEnabled(false);
            ui.Q<Button>("applyMission").clicked += ApplyMission;
            ui.Q<Button>("discardTaskDraft").clicked += RestoreTaskDraft;
            ui.Q<TextField>("taskWaypoints").RegisterValueChangedCallback(_ => {
                taskDraftDirty = true; taskLocalError = "";
            });
            CreateWorld();
            LoadRecording();
        }

        private void CreateWorld()
        {
            aircraft = new GameObject("Committed pose / no Rigidbody").transform;
            // Root axes are forward +X, up +Y, left +Z, matching the C R C^-1 contract.
            Part("Body", new Vector3(0, 0, 0), new Vector3(.26f, .09f, .17f),
                new Color(.22f, .29f, .34f), PrimitiveType.Cube);
            Part("Nose +body X", new Vector3(.17f, .025f, 0), new Vector3(.11f, .045f, .08f),
                new Color(1, .48f, .19f), PrimitiveType.Cube);
            for (int x = -1; x <= 1; x += 2)
            for (int z = -1; z <= 1; z += 2)
            {
                Part("Rotor", new Vector3(x * .177f, .025f, z * .177f),
                    new Vector3(.14f, .008f, .14f), new Color(.32f, .76f, .74f), PrimitiveType.Cylinder);
                Part("Arm", new Vector3(x * .09f, 0, z * .09f),
                    new Vector3(.23f, .025f, .025f), new Color(.35f, .40f, .45f), PrimitiveType.Cube,
                    Quaternion.Euler(0, -x * z * 45, 0));
            }
            var grid = new GameObject("Reference grid");
            referenceGrid = grid;
            for (int i = -15; i <= 15; i++)
            {
                DrawLine(grid.transform, new Vector3(i, 0, -15), new Vector3(i, 0, 15),
                    i == 0 ? new Color(.2f, .45f, .8f) : new Color(.22f, .28f, .32f), .012f);
                DrawLine(grid.transform, new Vector3(-15, 0, i), new Vector3(15, 0, i),
                    i == 0 ? new Color(.8f, .3f, .25f) : new Color(.22f, .28f, .32f), .012f);
            }
            trajectory = DrawLine(transform, Vector3.zero, Vector3.zero,
                new Color(.4f, .85f, .74f), .025f);
            trajectory.positionCount = 0;
            selectedTrajectory = DrawLine(transform, Vector3.zero, Vector3.zero,
                new Color(.22f, .76f, 1f), .038f);
            selectedTrajectory.gameObject.name = "Selected Python reference";
            selectedTrajectory.positionCount = 0;
            viewCamera = Camera.main;
            if (viewCamera == null) viewCamera = new GameObject("Viewer camera").AddComponent<Camera>();
            viewCamera.backgroundColor = new Color(.045f, .065f, .085f);
            viewCamera.clearFlags = CameraClearFlags.SolidColor;
            viewCamera.nearClipPlane = .05f;
            viewCamera.farClipPlane = 500;
            viewCamera.transform.position = new Vector3(5, 5, -7);
            var light = new GameObject("Viewer key light").AddComponent<Light>();
            light.type = LightType.Directional;
            light.intensity = 1.3f;
            light.transform.rotation = Quaternion.Euler(45, -30, 0);
            RenderSettings.ambientLight = new Color(.5f, .55f, .6f);
        }

        private void Part(string name, Vector3 position, Vector3 scale, Color color,
                          PrimitiveType shape, Quaternion? rotation = null)
        {
            GameObject part = GameObject.CreatePrimitive(shape);
            part.name = name;
            part.transform.SetParent(aircraft, false);
            part.transform.localPosition = position;
            part.transform.localScale = scale;
            part.transform.localRotation = rotation ?? Quaternion.identity;
            Destroy(part.GetComponent<Collider>());
            part.GetComponent<Renderer>().material.color = color;
        }

        private static LineRenderer DrawLine(Transform parent, Vector3 from, Vector3 to,
                                             Color color, float width)
        {
            var line = new GameObject("Display line").AddComponent<LineRenderer>();
            line.transform.SetParent(parent, false);
            line.material = new Material(Shader.Find("Sprites/Default"));
            line.startColor = line.endColor = color;
            line.startWidth = line.endWidth = width;
            line.positionCount = 2;
            line.SetPosition(0, from);
            line.SetPosition(1, to);
            return line;
        }

        private void LoadRecording()
        {
            connection.Dispose();
            online = false;
            playing = false;
            recording.Clear();
            TextAsset data = Resources.Load<TextAsset>("Viewer/DefaultReplay");
            if (data == null) { Set("status", "Replay asset missing; run Python export."); return; }
            foreach (string line in data.text.Split('\n'))
            {
                if (string.IsNullOrWhiteSpace(line)) continue;
                var frame = JsonUtility.FromJson<DisplayFrame>(line);
                if (!DisplayContract.Validate(frame)) throw new InvalidDataException("Invalid recorded frame");
                recording.Add(frame);
            }
            ResetRecording();
        }

        private void ResetRecording()
        {
            if (recording.Count == 0) return;
            playing = false;
            localRun = "offline-" + Guid.NewGuid().ToString("N");
            frameGate = new FrameGate();
            replayIndex = 0;
            playhead = recording[0].sim_time_s;
            ShowRecording();
        }

        private void ShowRecording()
        {
            DisplayFrame frame = recording[replayIndex];
            frame.run_id = localRun;
            frame.sequence = replayIndex;
            frame.playback_state = playing ? "RUNNING" : "PAUSED";
            Display(frame);
        }

        private void Connect()
        {
            if (!int.TryParse(ui.Q<TextField>("port").value, out int port) || port < 1 || port > 65535)
            { Set("reply", "Port must be 1..65535"); return; }
            frameGate = new FrameGate();
            current = null;
            online = true;
            lastReceive = Time.realtimeSinceStartupAsDouble;
            connection.Connect(port);
        }

        private void Control(string action)
        {
            if (online)
            {
                if (action == "play" && current != null && current.mission_task_valid
                    && ((current.mission_task.editable && taskDraftDirty) || connection.TaskPending))
                { taskLocalError = "Apply or discard the draft before starting."; return; }
                connection.Send(action, current?.run_id ?? connection.LastRunId);
                return;  // The local viewer cannot change the authoritative live clock.
            }
            if (action == "reset") ResetRecording();
            else playing = action == "play";
            RefreshLabels();
        }

        private void Update()
        {
            if (ui == null) return;
            if (online)
            {
                DisplayFrame frame = connection.TakeLatest();
                if (frame != null)
                {
                    lastReceive = Time.realtimeSinceStartupAsDouble;
                    Display(frame);
                }
            }
            else if (playing && recording.Count > 0)
            {
                playhead += Time.unscaledDeltaTime;
                int previous = replayIndex;
                while (replayIndex + 1 < recording.Count
                       && recording[replayIndex + 1].sim_time_s <= playhead) replayIndex++;
                if (previous != replayIndex) ShowRecording();
                if (replayIndex == recording.Count - 1) playing = false;
            }
            RefreshLabels();
        }

        private void Display(DisplayFrame frame)
        {
            if (!frameGate.Accept(frame, out bool newRun)) return;
            worldDisplay.Apply(frame);
            bool forest = worldDisplay.Scene != null && worldDisplay.Scene.forest != null;
            referenceGrid.SetActive(!forest);
            viewCamera.backgroundColor = forest ? new Color(.68f, .76f, .80f) : new Color(.045f, .065f, .085f);
            viewCamera.rect = forest ? new Rect(.245f, 0, .755f, 1) : new Rect(0, 0, 1, 1);
            bool curved = frame.rolling_planner_valid && frame.rolling_planner.Curved;
            if (newRun)
                UnityEngine.Rendering.OnDemandRendering.renderFrameInterval =
                    frame.rolling_planner_valid && frame.rolling_planner.SpeedTier ? 2 : 1;
            if (newRun && forest) following = curved;
            if (newRun) { trail.Clear(); trajectory.positionCount = 0; lastTrailIndex = -1; }
            if (newRun) followDirection = Vector3.right;
            current = frame;
            var selected = curved ? frame.rolling_planner.selected_reference?.points_enu_m : null;
            selectedTrajectory.positionCount = selected == null ? 0 : selected.Length / 3;
            for (int i = 0; i < selectedTrajectory.positionCount; i++)
                selectedTrajectory.SetPosition(i,
                    new Vector3((float)selected[3*i], (float)selected[3*i+2], (float)selected[3*i+1]));
            double[] q = DisplayContract.Rotation(frame.attitude_wxyz);
            aircraft.rotation = new Quaternion((float)q[0], (float)q[1], (float)q[2], (float)q[3]);
            if (frame.position_valid)
            {
                double[] p = DisplayContract.Position(frame.position_enu_m);
                aircraft.position = new Vector3((float)p[0], (float)p[1], (float)p[2]);
                if (frame.state_index != lastTrailIndex)
                {
                    trail.Add(aircraft.position);
                    if (trail.Count > 4096) trail.RemoveAt(0);
                    trajectory.positionCount = trail.Count;
                    trajectory.SetPositions(trail.ToArray());
                    lastTrailIndex = frame.state_index;
                }
            }
            else
            {
                // Explicit orientation display anchor, not a fabricated recorded position.
                aircraft.position = new Vector3(0, 1, 0);
            }
        }

        private void LateUpdate()
        {
            if (viewCamera == null || aircraft == null) return;
            if (following && current != null && current.rolling_planner_valid
                && current.rolling_planner.Curved)
            {
                UpdateCurveCamera();
                return;
            }
            Vector3 focus = following ? aircraft.position : Vector3.up;
            Vector3 offset = following ? new Vector3(4, 3, -5) : new Vector3(11, 12, -15);
            viewCamera.transform.position = Vector3.Lerp(viewCamera.transform.position,
                focus + offset, 1 - Mathf.Exp(-5 * Time.unscaledDeltaTime));
            viewCamera.transform.LookAt(focus);
        }

        private void UpdateCurveCamera()
        {
            float blend = 1 - Mathf.Exp(-4 * Time.unscaledDeltaTime);
            if (current.velocity_valid)
            {
                var velocity = current.velocity_enu_mps;
                var horizontal = new Vector3((float)velocity[0], 0, (float)velocity[1]);
                if (horizontal.sqrMagnitude > .0016f)
                    followDirection = Vector3.Slerp(followDirection, horizontal.normalized, blend);
            }
            Vector3 body = aircraft.position;
            Vector3 desired = body - 2.1f * followDirection + 1.25f * Vector3.up
                + .6f * Vector3.Cross(Vector3.up, followDirection);
            Vector3 next = Vector3.Lerp(viewCamera.transform.position, desired, blend);
            viewCamera.transform.position = worldDisplay.ClearCameraPosition(body, next);
            viewCamera.transform.LookAt(body + .42f * followDirection);
        }

        private static string VectorText(double[] vector)
        {
            return $"{vector[0],7:F3}  {vector[1],7:F3}  {vector[2],7:F3}";
        }

        private void RefreshLabels()
        {
            RefreshMonitor();
            RefreshMissionTask();
            bool rolling = current != null && current.rolling_planner_valid;
            ui.Q("rollingPanel").EnableInClassList("hidden", !rolling);
            if (rolling)
            {
                var p = current.rolling_planner;
                Set("rollingTitle", p.AsyncRolling ? "CURVE ROLLING / ASYNC 1.00 m/s EXPERIMENT" : p.SpeedTier ? "CURVE ROLLING / 1.00 m/s EXPERIMENT" : p.Curved ? "CURVE ROLLING / EXPERIMENTAL" : "COLLINEAR ROLLING / EXPERIMENTAL");
                Set("rollingState", p.Curved
                    ? $"{p.status} / {p.curve_commits} curves + {p.straight_commits} straight joins"
                    : $"{p.status} / {p.commits} continuous joins from {p.attempts} attempts");
                var v = current.velocity_enu_mps;
                double speed = current.velocity_valid ? Math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]) : 0;
                Set("rollingDetail", p.Curved
                    ? $"Plant speed {speed:F3} m/s · reference cap {p.reference_speed_mps:F2} m/s\nCyan: selected reference · green: flown history\n"
                        + (p.AsyncRolling ? "Preset route · future joins; certified stop fallback"
                            : "Preset route · stops at curve ends")
                    : "0.15 m/s reference. Collinear joins only; corners keep stops. Preset route; waypoint editing unavailable in this mode.");
            }
            if (current == null)
            { Set("status", connection.Status); return; }
            double age = online ? Time.realtimeSinceStartupAsDouble - lastReceive : 0;
            string state = online ? current.playback_state : playing ? "RUNNING" : "PAUSED";
            if (online && (!connection.Connected || age >= 1)) state = "DISCONNECTED / pose held";
            else if (online && age >= .2) state = "STALE / pose held";
            if (state == "COMPLETED" && current.mission_state == "FAILED")
                state = "MISSION FAILED / replay complete";
            if (current.mode == "LIVE_ESTIMATED_AUTONOMY") state += " / " + current.mission_state;
            Set("status", state);
            bool observedMap = !string.IsNullOrEmpty(current.world_sha256)
                && worldDisplay.Scene.map_source == "SENSOR_OBSERVED_MAP_WITH_AUDIT_TRUTH";
            bool forest = observedMap && worldDisplay.Scene.forest != null;
            Set("title", forest ? $"Forest {(worldDisplay.Scene.patrol != null ? "patrol" : "crossing")} / L{worldDisplay.Scene.forest.level}" : "Flight viewer");
            ui.Q<Button>("layers").text = "Debug layers: " + (worldDisplay.DebugVisible ? "on" : "off");
            Set("mode", forest
                ? $"{(worldDisplay.Scene.forest.level == 1 ? "Irregular sparse trees" : worldDisplay.Scene.forest.level == 2 ? "Mixed-density tree clusters" : worldDisplay.Scene.forest.level == 3 ? "Turns and dead ends" : "Three inspections and return home")}. Feedback: {current.observation_source}; body: Python plant truth. Solid trunks + canopies. Debug: sensed voxels and safety bounds."
                : observedMap
                ? "Sensor-observed map navigation / recorded Python plant states. Red: truth audit only; blue: observed voxels; amber: committed path. Ideal depth 120° / 4 m."
                : !string.IsNullOrEmpty(current.world_sha256)
                ? "Known-map static obstacle navigation / recorded Python plant states. "
                    + (current.observation_source == "ESTIMATED" ? "Estimated feedback with simulated aiding. " : "Truth feedback. ")
                    + "Amber: planned route; green: actual trajectory."
                : !string.IsNullOrEmpty(current.scenario_id)
                ? current.observation_source == "ESTIMATED"
                    ? "Estimated feedback navigation / recorded Python plant states. Simulated IMU + position/heading aiding. No obstacle avoidance."
                    : "Truth navigation / replay of committed Python plant states. No obstacle avoidance."
                : current.position_valid
                    ? "Fixed-attitude research benchmark. No autonomous navigation or ground contact."
                    : "Orientation display only. Position was not recorded in this artifact.");
            Set("time", $"{current.sim_time_s:F3} s    /    state {current.state_index}");
            if (current.heading_monitor_valid && current.heading_monitor != null && current.heading_monitor.operation_mode == "SENSOR_RECOMPUTE")
                Set("mode", "RECORDED FLIGHT / MONITOR RECOMPUTE. Aircraft follows committed states; the rebuild button controls monitoring only.");
            if (current.mode == "LIVE_ESTIMATED_AUTONOMY")
                Set("mode", "LIVE AUTONOMOUS FLIGHT / L2 forest. Python runs noisy sensor estimation, observed-map planning and flight control. Pause holds simulation time; Reset starts a new simulation.");
            Set("position", current.position_valid ? VectorText(current.position_enu_m) : "NOT RECORDED");
            if (rolling) Set("mode", current.rolling_planner.Curved
                ? (current.rolling_planner.SpeedTier
                    ? "LIVE AUTONOMOUS FLIGHT / L1 near-1 m/s preset. Python plant and clock; estimated feedback and 6 m simulated depth."
                    : "LIVE AUTONOMOUS FLIGHT / OPTIONAL CURVE ROLLING. Python plant and clock; estimated feedback and observed-map planning.")
                : "LIVE AUTONOMOUS FLIGHT / OPTIONAL COLLINEAR ROLLING. Python owns physics, clock and control; Unity displays committed states.");
            Set("velocity", current.velocity_valid ? VectorText(current.velocity_enu_mps) : "NOT RECORDED");
            double[] q = current.attitude_wxyz;
            double roll = Math.Atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
            double pitch = Math.Asin(Math.Max(-1, Math.Min(1, 2 * (q[0] * q[2] - q[3] * q[1]))));
            double yaw = Math.Atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
            Set("attitude", $"{roll * 180 / Math.PI:F2}°   {pitch * 180 / Math.PI:F2}°   {yaw * 180 / Math.PI:F2}°");
            string navigation = string.IsNullOrEmpty(current.scenario_id) ? ""
                : $"Task: {current.scenario_id} / {current.mission_state}\n"
                  + (current.reference_enu_m != null && current.reference_enu_m.Length == 3
                    ? $"Reference ENU: {VectorText(current.reference_enu_m)}\n" : "");
            string map = string.IsNullOrEmpty(current.world_sha256) ? ""
                : observedMap
                    ? $"Observed map: revision {worldDisplay.Scene.map_revision} / {worldDisplay.Scene.observed_voxel_count} voxels\nTruth geometry: audit display only\n"
                    : $"Map: {worldDisplay.Scene.world_id} / complete known geometry\n";
            if (observedMap && worldDisplay.Scene.patrol != null)
            {
                PatrolScene patrol = worldDisplay.Scene.patrol;
                navigation += $"Patrol: {patrol.phase} / {patrol.target_id}\n"
                    + $"Inspections: {patrol.inspections_completed} / {patrol.inspections_total}\n";
            }
            Set("source", navigation + map + $"Body pose: {current.attitude_source}\nFeedback: {current.observation_source}\n"
                + $"Source: {Path.GetFileName(current.source_label)}\nRun: {current.run_id}");
            Set("reply", online ? current.playback_state == "FAILED"
                ? "Flight failed: " + current.run_reason : connection.LastReply
                : "Recorded states / playback clock only");
        }

        private bool CanRequestMonitorRebuild()
        {
            return online && connection.Connected && !connection.RebuildPending && current != null
                && Time.realtimeSinceStartupAsDouble - lastReceive < .2
                && current.playback_state == "RUNNING" && current.heading_monitor_valid && current.heading_monitor != null
                && current.heading_monitor.rebuild_allowed
                && current.heading_monitor.operation_mode != "RECORDED_LOG";
        }

        private bool CanEditMission()
        {
            return online && connection.Connected && current != null && current.mission_task_valid
                && current.mode == "LIVE_ESTIMATED_AUTONOMY" && current.mission_task.editable
                && current.playback_state == "PAUSED" && current.state_index == 1
                && Time.realtimeSinceStartupAsDouble - lastReceive < .2 && !connection.TaskPending;
        }

        private void RestoreTaskDraft()
        {
            if (current == null || !current.mission_task_valid) return;
            var lines = new List<string>();
            foreach (var point in current.mission_task.waypoints)
            {
                var p = point.position_enu_m;
                lines.Add(string.Join(" ", Array.ConvertAll(p, x => x.ToString("0.###", CultureInfo.InvariantCulture))));
            }
            ui.Q<TextField>("taskWaypoints").SetValueWithoutNotify(string.Join("\n", lines));
            taskDraftDirty = false; taskLocalError = "";
        }

        private void ApplyMission()
        {
            if (!CanEditMission()) return;
            var lines = ui.Q<TextField>("taskWaypoints").value.Split(new[] { '\n' }, StringSplitOptions.RemoveEmptyEntries);
            if (lines.Length < 1 || lines.Length > 4)
            { taskLocalError = "Provide 1 to 4 lines of east north up coordinates."; return; }
            var points = new List<MissionWaypoint>();
            foreach (string line in lines)
            {
                var parts = line.Split(new[] { ' ', '\t', ',', '\r' }, StringSplitOptions.RemoveEmptyEntries);
                var values = new double[3];
                if (parts.Length != 3)
                { taskLocalError = "Each waypoint needs three ENU coordinates."; return; }
                for (int i = 0; i < 3; i++)
                    if (!double.TryParse(parts[i], NumberStyles.Float, CultureInfo.InvariantCulture, out values[i])
                        || !DisplayContract.Finite(values[i]))
                    { taskLocalError = "Coordinates must be finite numbers with a decimal point."; return; }
                points.Add(new MissionWaypoint { position_enu_m = values });
            }
            taskLocalError = "";
            connection.SendMission(new MissionTaskRequest { waypoints = points.ToArray() },
                current.run_id, current.mission_task.sha256);
        }

        private void RefreshMissionTask()
        {
            bool live = current != null && current.mode == "LIVE_ESTIMATED_AUTONOMY";
            var task = current != null && current.mission_task_valid ? current.mission_task : null;
            ui.Q("taskPanel").EnableInClassList("hidden", !live || task == null
                || current.rolling_planner_valid);
            ui.Q("monitorPanel").EnableInClassList("hidden", live && !current.heading_monitor_valid);
            bool editable = CanEditMission();
            ui.Q<TextField>("taskWaypoints").SetEnabled(editable);
            ui.Q<Button>("applyMission").SetEnabled(editable);
            ui.Q<Button>("discardTaskDraft").SetEnabled(editable && taskDraftDirty);
            ui.Q<Button>("play").SetEnabled(!live || (!connection.TaskPending
                && !(task != null && task.editable && taskDraftDirty)));
            ui.Q<Button>("reset").SetEnabled(!live || !connection.TaskPending);
            if (task == null) return;
            if (taskShownRun != current.run_id || taskShownSha != task.sha256)
            {
                taskShownRun = current.run_id; taskShownSha = task.sha256;
                RestoreTaskDraft();
            }
            Set("taskActive", $"Active {(task.source == "DEFAULT_PRESET" ? "preset" : "operator task")}: {task.sha256.Substring(0, 12)} / {task.completed_count} of {task.waypoints.Length} reached");
            string hint = taskLocalError != "" ? taskLocalError
                : connection.TaskPending ? connection.TaskReply
                : connection.TaskReply != "" ? connection.TaskReply
                : taskDraftDirty ? "Draft only. Apply creates a new paused run; nothing flies yet."
                : editable ? "Sanity checks only. Takeoff, route and landing require observed-space certification."
                : "Task locked. Reset to a fresh paused run before editing.";
            Set("taskHint", hint);
        }

        private void RequestMonitorRebuild()
        {
            if (!CanRequestMonitorRebuild()) return;
            connection.Send("rebuild_monitor", current.run_id, current.heading_monitor.record_id);
            RefreshMonitor();
        }

        private void RefreshMonitor()
        {
            var button = ui.Q<Button>("rebuildMonitor");
            button.SetEnabled(CanRequestMonitorRebuild());
            var m = current != null && current.heading_monitor_valid ? current.heading_monitor : null;
            bool fresh = !online || (connection.Connected && Time.realtimeSinceStartupAsDouble - lastReceive < .2);
            var label = ui.Q<Label>("monitorStatus");
            label.EnableInClassList("monitor-available", m != null && fresh && m.available && m.status != "HEADING_DISAGREEMENT");
            label.EnableInClassList("monitor-alert", m != null && fresh && m.available && m.status == "HEADING_DISAGREEMENT");
            label.EnableInClassList("monitor-unavailable", m != null && fresh && !m.available);
            label.EnableInClassList("monitor-unknown", m == null || !fresh);
            if (m == null)
            {
                Set("monitorStatus", "No monitor connected");
                Set("monitorRecord", "Record: not available");
                Set("monitorWindow", "Window: not available");
                Set("monitorRebuild", "Rebuild: not requested");
                Set("monitorHint", "Connect Python with a monitor source. No flight-control reset.");
                return;
            }
            string status = m.available ? m.status == "HEADING_DISAGREEMENT" ? "Alert: heading disagreement" : "Available: no change detected"
                : m.status == "UNAVAILABLE_POSITION_AID" ? "Unavailable: position missing"
                : m.status == "UNAVAILABLE_RESULT_AGE" ? "Unavailable: result expired"
                : m.status == "PENDING_RESULT" ? "Checking sensor window"
                : m.status == "WARMUP" ? "Collecting sensor window"
                : m.status == "STOPPED" ? "Monitor stopped" : "Monitor unavailable";
            Set("monitorStatus", fresh ? status : "Monitor link stale / state held");
            Set("monitorRecord", "Record: " + (string.IsNullOrEmpty(m.record_id) ? "not tagged" : m.record_id));
            Set("monitorWindow", m.has_window ? $"Last accepted window: {m.window_start_s:F2} - {m.window_end_s:F2} s" : "No accepted window in this record");
            string rebuild = m.rebuild_phase == "VALIDATED" ? "Fresh record checked"
                : m.rebuild_phase == "WARMUP" ? Math.Max(0, m.record_origin_s + m.window_s - current.sim_time_s) > 0
                    ? $"Fresh record: {Math.Max(0, m.record_origin_s + m.window_s - current.sim_time_s):F1} s of data still needed" : "Fresh record: calculation pending"
                : m.rebuild_phase == "REJECTED" ? "Request rejected: " + m.last_rejection
                : m.rebuild_phase == "QUEUED" || connection.RebuildPending ? "Request queued; awaiting admission"
                : m.latched ? "Explicit rebuild required" : "No rebuild requested";
            Set("monitorRebuild", rebuild);
            string hint = !fresh ? "Reconnect before sending a monitor request."
                : m.operation_mode == "RECORDED_LOG" ? "Recorded monitor events / read only. No flight-control reset."
                : current.playback_state != "RUNNING" ? "Resume the source before requesting a rebuild."
                : !string.IsNullOrEmpty(connection.RebuildReply) ? connection.RebuildReply
                : m.rebuild_allowed ? "Starts a new monitor record; it does not reset flight control."
                : MonitorBlockText(m.rebuild_block_reason);
            Set("monitorHint", hint);
            label.tooltip = m.status;
        }

        private static string MonitorBlockText(string reason)
        {
            switch (reason)
            {
                case "POSITION_NOT_RETURNED": return "Waiting for position aiding to return.";
                case "PRIMARY_NOT_READY": return "The primary estimator is not ready.";
                case "WORKER_BUSY": return "Waiting for the current calculation to finish.";
                case "BUDGET_EXHAUSTED": return "This session has already been rebuilt.";
                case "REQUEST_QUEUED": return "Checking the request at the next synchronized boundary.";
                case "RECORDING_FINISHED": return "The recorded flight has ended.";
                default: return "Rebuilding is unavailable for the current monitor state.";
            }
        }

        private void Set(string name, string value) { ui.Q<Label>(name).text = value; }
        private void OnDestroy() { connection.Dispose(); }
    }
}
