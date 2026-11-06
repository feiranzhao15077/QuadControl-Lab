using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using System.Text;

namespace QuadControl.Viewer
{
    [Serializable]
    public sealed class DisplayFrame
    {
        public string schema;
        public string kind;
        public string run_id;
        public long sequence;
        public long state_index;
        public double sim_time_s;
        public bool position_valid;
        public bool velocity_valid;
        public double[] position_enu_m;
        public double[] velocity_enu_mps;
        public double[] attitude_wxyz;
        public double[] angular_velocity_flu_radps;
        public string observation_source;
        public string attitude_source;
        public string source_label;
        public string source_sha256;
        public string playback_state;
        public string mode;
        public string scenario_id;
        public string mission_state;
        public double[] reference_enu_m;
        public string world_json, world_sha256;
        public string request_id;
        public bool accepted;
        public string reason;
        public string run_reason;
        public HeadingMonitorDisplay heading_monitor;
        public bool heading_monitor_valid;
        public MissionTaskDisplay mission_task;
        public bool mission_task_valid;
        public string task_sha256;
        public RollingPlannerDisplay rolling_planner;
        public bool rolling_planner_valid;
    }

    [Serializable] public sealed class RollingPlannerDisplay
    {
        public string schema, model, authority, status;
        public int attempts, commits;
        public int curve_commits, straight_commits;
        public double reference_speed_mps;
        public bool preset_only;
        public SelectedReferenceDisplay selected_reference;
        public bool AsyncRolling => model == "OBSERVED_FUTURE_JOIN_PROCESS_V1";
        public bool SpeedTier => model == "OBSERVED_CURVE_SPEED_100_EXPERIMENT_V1" || AsyncRolling;
        public bool Curved => model == "OBSERVED_CURVED_ROLLING_EXPERIMENT_V1" || SpeedTier;
    }

    [Serializable] public sealed class SelectedReferenceDisplay
    {
        public double start_s, duration_s;
        public string certificate_sha256;
        public double[] points_enu_m;
    }

    [Serializable] public sealed class MissionWaypoint
    { public double[] position_enu_m; }
    [Serializable] public sealed class MissionTaskRequest
    {
        public string schema = "quadcontrol.mission-task.v1";
        public MissionWaypoint[] waypoints;
    }
    [Serializable] public sealed class MissionTaskDisplay
    {
        public string schema, authority, sha256, source, source_request_id, admission;
        public MissionWaypoint[] waypoints;
        public bool editable;
        public int target_index, completed_count;
    }

    [Serializable]
    public sealed class HeadingMonitorDisplay
    {
        public string schema, authority, model, status;
        public double observed_time_s, record_origin_s, window_start_s, window_end_s;
        public double window_s, maximum_result_age_s;
        public bool available, latched, has_window, rebuild_allowed;
        public string record_id, rebuild_phase, rebuild_block_reason, last_rejection, operation_mode;
    }

    [Serializable]
    public sealed class ViewerCommand
    {
        public string schema = DisplayContract.Schema;
        public string kind = "command";
        public string run_id;
        public string request_id;
        public string action;
        public string expected_record_id;
        public string reason;
        public string expected_task_sha256;
        public MissionTaskRequest mission;
    }

    // Pure managed contract: also exercised without an Editor or graphics device.
    public static class DisplayContract
    {
        public const string Schema = "quadcontrol.viewer.v1";
        public const int MaxPacketBytes = 65536;

        public static bool Finite(double number)
        {
            return !double.IsNaN(number) && !double.IsInfinity(number);
        }

        private static bool Vector(double[] vector, int size, bool required)
        {
            if (vector == null || vector.Length == 0) return !required;
            if (!required || vector.Length != size) return false;
            foreach (double number in vector) if (!Finite(number)) return false;
            return true;
        }

        public static bool Validate(DisplayFrame frame)
        {
            if (frame == null || frame.schema != Schema || frame.kind != "state"
                || string.IsNullOrEmpty(frame.run_id) || frame.sequence < 0
                || frame.state_index < 0 || !Finite(frame.sim_time_s) || frame.sim_time_s < 0
                || string.IsNullOrEmpty(frame.observation_source)
                || frame.attitude_source != "PLANT_TRUTH"
                || !Vector(frame.position_enu_m, 3, frame.position_valid)
                || !Vector(frame.velocity_enu_mps, 3, frame.velocity_valid)
                || !Vector(frame.attitude_wxyz, 4, true)
                || !Vector(frame.angular_velocity_flu_radps, 3, true)) return false;
            if (!string.IsNullOrEmpty(frame.scenario_id)
                && (string.IsNullOrEmpty(frame.mission_state) || !Vector(frame.reference_enu_m, 3, true)))
                return false;
            if (!ValidWorldIdentity(frame.world_json, frame.world_sha256)) return false;
            if (frame.heading_monitor_valid && (frame.heading_monitor == null
                || !ValidMonitor(frame.heading_monitor, frame.sim_time_s))) return false;
            if (frame.mission_task_valid && (!ValidMissionTask(frame.mission_task)
                || frame.mode != "LIVE_ESTIMATED_AUTONOMY"
                || (frame.mission_task.editable && (frame.playback_state != "PAUSED"
                    || frame.state_index != 1 || frame.mission_state != "READY")))) return false;
            double norm = 0;
            if (frame.rolling_planner_valid && (!ValidRolling(frame.rolling_planner)
                || frame.mode != "LIVE_ESTIMATED_AUTONOMY"
                || (frame.rolling_planner.Curved
                    && frame.rolling_planner.selected_reference?.points_enu_m?.Length == 75
                    && (frame.sim_time_s < frame.rolling_planner.selected_reference.start_s - 1e-9
                        || frame.sim_time_s >= frame.rolling_planner.selected_reference.start_s
                            + frame.rolling_planner.selected_reference.duration_s))
                || (frame.mission_task_valid && frame.mission_task.editable))) return false;
            foreach (double value in frame.attitude_wxyz) norm += value * value;
            return Math.Abs(Math.Sqrt(norm) - 1) <= 1e-6;
        }

        public static bool ValidRolling(RollingPlannerDisplay p)
        {
            if (p == null || p.authority != "REFERENCE_PLANNING_ONLY" || !p.preset_only
                || p.attempts < 0 || p.commits < 0 || p.commits > p.attempts
                || !Finite(p.reference_speed_mps) || Math.Abs(p.reference_speed_mps - (p.SpeedTier ? 1.0 : .15)) >= 1e-12)
                return false;
            bool line = p.status == "ROLLING_SEGMENT" || p.status == "STOP_TO_STOP_SEGMENT";
            bool idle = p.status == "INITIALIZING" || p.status == "HOLD_OR_VERTICAL";
            if (!p.Curved)
                return p.schema == "quadcontrol.rolling-display.v1"
                    && p.model == "OBSERVED_COLLINEAR_C2_ROLLING_V1" && (line || idle);
            if (p.schema != "quadcontrol.rolling-display.v2" || p.curve_commits < 0
                || p.straight_commits < 0 || p.straight_commits != p.commits - p.curve_commits)
                return false;
            var r = p.selected_reference;
            if (idle) return r?.points_enu_m == null || r.points_enu_m.Length == 0;
            bool curve = p.status == "CURVE_SEGMENT";
            return (line || curve) && r != null && Vector(r.points_enu_m, 75, true)
                && Finite(r.start_s) && r.start_s >= 0 && Finite(r.duration_s) && r.duration_s > 0
                && (curve ? p.curve_commits > 0 && IsSha256(r.certificate_sha256)
                    : string.IsNullOrEmpty(r.certificate_sha256));
        }

        public static bool ValidMonitor(HeadingMonitorDisplay m, double now)
        {
            if (m == null) return true;
            if (m.schema != "quadcontrol.heading-monitor-display.v1"
                || m.authority != "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION"
                || string.IsNullOrEmpty(m.model) || string.IsNullOrEmpty(m.status)
                || string.IsNullOrEmpty(m.rebuild_phase) || string.IsNullOrEmpty(m.rebuild_block_reason)
                || (m.operation_mode != "RECORDED_LOG" && m.operation_mode != "SENSOR_RECOMPUTE"
                    && m.operation_mode != "LIVE_AUTONOMY")) return false;
            double[] times = { m.observed_time_s, m.record_origin_s, m.window_start_s,
                m.window_end_s, m.window_s, m.maximum_result_age_s };
            foreach (double value in times) if (!Finite(value) || value < 0) return false;
            if (m.observed_time_s > now + 1e-9 || m.record_origin_s > now + 1e-9
                || m.window_s <= 0 || m.maximum_result_age_s <= 0) return false;
            if (m.has_window && (m.window_start_s < m.record_origin_s - 1e-9
                || m.window_end_s < m.window_start_s || m.window_end_s > now + 1e-9)) return false;
            if (m.available && (m.latched || !m.has_window
                || (m.status != "NO_CHANGE_EVIDENCE" && m.status != "HEADING_DISAGREEMENT")
                || now - m.window_end_s > m.maximum_result_age_s + 1e-9)) return false;
            if (m.rebuild_allowed && (m.operation_mode == "RECORDED_LOG" || !m.latched
                || m.status != "UNAVAILABLE_POSITION_AID")) return false;
            return true;
        }

        public static bool ValidMissionTask(MissionTaskDisplay task)
        {
            if (task == null || task.schema != "quadcontrol.mission-task-display.v1"
                || task.authority != "PRESTART_TASK_SELECTION_ONLY"
                || !IsSha256(task.sha256)
                || (task.source != "DEFAULT_PRESET" && task.source != "OPERATOR_PRESTART")
                || task.source_request_id == null || task.source_request_id.Length > 80
                || task.waypoints == null || task.waypoints.Length < 1 || task.waypoints.Length > 4
                || task.target_index < 0 || task.target_index >= task.waypoints.Length
                || task.completed_count < 0 || task.completed_count > task.waypoints.Length) return false;
            foreach (var waypoint in task.waypoints)
            {
                if (waypoint == null || !Vector(waypoint.position_enu_m, 3, true)) return false;
                var p = waypoint.position_enu_m;
                if (Math.Abs(p[2] - 2.5) > 1e-12 || Math.Abs(p[0]) > 8 || Math.Abs(p[1]) > 8)
                    return false;
                foreach (double value in p)
                    if (Math.Abs(value / .5 - Math.Round(value / .5)) > 1e-12) return false;
            }
            return true;
        }

        public static double[] Position(double[] enu)
        {
            return new[] { enu[0], enu[2], enu[1] };
        }

        private static bool IsSha256(string value)
        {
            if (value == null || value.Length != 64) return false;
            foreach (char c in value)
                if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
            return true;
        }

        public static bool ValidWorldIdentity(string raw, string sha)
        {
            if (string.IsNullOrEmpty(raw)) return string.IsNullOrEmpty(sha);
            if (string.IsNullOrEmpty(sha)) return false;
            using (var hash = SHA256.Create())
            {
                string actual = BitConverter.ToString(hash.ComputeHash(Encoding.UTF8.GetBytes(raw)))
                    .Replace("-", "").ToLowerInvariant();
                return actual == sha;
            }
        }

        public static double[] Rotation(double[] wxyz)
        {
            return new[] { -wxyz[1], -wxyz[3], -wxyz[2], wxyz[0] };
        }
    }

    public sealed class FrameGate
    {
        private readonly HashSet<string> retiredRuns = new HashSet<string>();
        private string activeRun;
        private long sequence = -1;
        private long stateIndex = -1;
        private double simulationTime = -1;

        public bool Accept(DisplayFrame frame, out bool newRun)
        {
            newRun = false;
            if (!DisplayContract.Validate(frame) || retiredRuns.Contains(frame.run_id)) return false;
            if (frame.run_id != activeRun)
            {
                if (activeRun != null) retiredRuns.Add(activeRun);
                activeRun = frame.run_id;
                sequence = -1;
                stateIndex = -1;
                simulationTime = -1;
                newRun = true;
            }
            if (frame.sequence <= sequence || frame.state_index < stateIndex
                || frame.sim_time_s < simulationTime) return false;
            sequence = frame.sequence;
            stateIndex = frame.state_index;
            simulationTime = frame.sim_time_s;
            return true;
        }
    }
}
