using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Web.Script.Serialization;
using QuadControl.Viewer;

public static class ViewerContractCheck
{
    private static void Require(bool value, string message)
    { if (!value) throw new Exception(message); }

    private static double[] Numbers(object value)
    {
        var values = (object[])value;
        return Array.ConvertAll(values, v => Convert.ToDouble(v, CultureInfo.InvariantCulture));
    }

    private static DisplayFrame Sample(string run, long sequence, long index, double time)
    {
        return new DisplayFrame {
            schema = DisplayContract.Schema, kind = "state", run_id = run, sequence = sequence,
            state_index = index, sim_time_s = time, position_valid = true, velocity_valid = true,
            position_enu_m = new double[] { 1, 2, 3 }, velocity_enu_mps = new double[] { 0, 0, 0 },
            attitude_wxyz = new double[] { 1, 0, 0, 0 },
            angular_velocity_flu_radps = new double[] { 0, 0, 0 },
            observation_source = "IDEAL_BENCHMARK", attitude_source = "PLANT_TRUTH"
        };
    }

    private static double[] Rotate(double[] q, double[] v)
    {
        double w = q[0], x = q[1], y = q[2], z = q[3];
        return new[] {
            (1-2*(y*y+z*z))*v[0] + 2*(x*y-w*z)*v[1] + 2*(x*z+w*y)*v[2],
            2*(x*y+w*z)*v[0] + (1-2*(x*x+z*z))*v[1] + 2*(y*z-w*x)*v[2],
            2*(x*z-w*y)*v[0] + 2*(y*z+w*x)*v[1] + (1-2*(x*x+y*y))*v[2]
        };
    }

    private static double CheckRotation(double[] native)
    {
        double[] xyzw = DisplayContract.Rotation(native);
        // The Unity Transform receives float components. Include that quantization.
        var actual = new[] { (double)(float)xyzw[3], (double)(float)xyzw[0],
                             (double)(float)xyzw[1], (double)(float)xyzw[2] };
        double norm = 0; foreach (double n in actual) norm += n*n;
        norm = Math.Sqrt(norm); for (int i = 0; i < 4; i++) actual[i] /= norm;
        double maximum = 0;
        for (int axis = 0; axis < 3; axis++)
        {
            var unityBasis = new double[3]; unityBasis[axis] = 1;
            double[] expected = DisplayContract.Position(Rotate(native, DisplayContract.Position(unityBasis)));
            double[] rotated = Rotate(actual, unityBasis);
            double distance = 0;
            for (int i = 0; i < 3; i++) distance += Math.Pow(expected[i]-rotated[i], 2);
            maximum = Math.Max(maximum, Math.Sqrt(distance));
        }
        Require(maximum < 1e-3, "Orientation mapping exceeded gate");
        return maximum;
    }

    public static int Main(string[] args)
    {
        var taskFrame = Sample("task", 1, 1, .001);
        taskFrame.mode = "LIVE_ESTIMATED_AUTONOMY";
        taskFrame.playback_state = "PAUSED"; taskFrame.mission_state = "READY";
        taskFrame.mission_task = new MissionTaskDisplay();
        Require(DisplayContract.Validate(taskFrame), "Legacy inline empty task rejected");
        taskFrame.mission_task_valid = true;
        Require(!DisplayContract.Validate(taskFrame), "Empty explicitly present task accepted");
        taskFrame.mission_task = new MissionTaskDisplay {
            schema = "quadcontrol.mission-task-display.v1", authority = "PRESTART_TASK_SELECTION_ONLY",
            sha256 = new string('a', 64), source = "DEFAULT_PRESET", source_request_id = "",
            editable = true, waypoints = new[] { new MissionWaypoint {
                position_enu_m = new double[] { 5, 0, 2.5 }
            } }
        };
        Require(DisplayContract.Validate(taskFrame), "Valid prestart task rejected");
        taskFrame.state_index = 2;
        Require(!DisplayContract.Validate(taskFrame), "Late editable task accepted");
        taskFrame.mission_task.editable = false;
        Require(DisplayContract.Validate(taskFrame), "Locked task rejected");
        taskFrame.mission_task.waypoints[0].position_enu_m[0] = 99;
        Require(!DisplayContract.Validate(taskFrame), "Out-of-bound task accepted");
        var legacyInline = Sample("legacy", 1, 1, 1);
        legacyInline.heading_monitor = new HeadingMonitorDisplay();
        Require(DisplayContract.Validate(legacyInline), "Legacy inline empty monitor object rejected");
        legacyInline.heading_monitor_valid = true;
        Require(!DisplayContract.Validate(legacyInline), "Empty explicitly present monitor accepted");
        var monitorFrame = Sample("monitor", 1, 1, 21);
        monitorFrame.heading_monitor = new HeadingMonitorDisplay {
            schema = "quadcontrol.heading-monitor-display.v1",
            authority = "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION", model = "test",
            status = "NO_CHANGE_EVIDENCE", available = true, has_window = true,
            observed_time_s = 20.8, window_start_s = 0, window_end_s = 20,
            window_s = 20, maximum_result_age_s = 4, rebuild_phase = "NOT_REQUESTED",
            rebuild_block_reason = "READ_ONLY_RECORDING", operation_mode = "RECORDED_LOG"
        };
        monitorFrame.heading_monitor_valid = true;
        Require(DisplayContract.Validate(monitorFrame), "Valid monitor snapshot rejected");
        monitorFrame.heading_monitor.rebuild_allowed = true;
        Require(!DisplayContract.Validate(monitorFrame), "Recorded monitor granted a rebuild control");
        monitorFrame.heading_monitor.rebuild_allowed = false;
        monitorFrame.sim_time_s = 24.005;
        Require(!DisplayContract.Validate(monitorFrame), "Expired availability accepted");
        monitorFrame.heading_monitor.available = false;
        monitorFrame.heading_monitor.status = "UNAVAILABLE_RESULT_AGE";
        Require(DisplayContract.Validate(monitorFrame), "Explicit expired state rejected");
        Require(DisplayContract.ValidWorldIdentity("{}",
            "44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a"), "Valid world hash rejected");
        Require(!DisplayContract.ValidWorldIdentity("{ }",
            "44136fa355b3678a1146ad16f7e8649e94fb4fc21fe77e8310c060f61caaff8a"), "Mutated world accepted");
        var gate = new FrameGate(); bool newRun;
        Require(gate.Accept(Sample("A", 1, 1, .001), out newRun) && newRun, "First run");
        Require(!gate.Accept(Sample("A", 1, 1, .001), out newRun), "Duplicate accepted");
        Require(!gate.Accept(Sample("A", 2, 0, 0), out newRun), "Old state accepted");
        Require(gate.Accept(Sample("B", 0, 0, 0), out newRun) && newRun, "Reset rejected");
        Require(!gate.Accept(Sample("A", 100, 2, .002), out newRun), "Retired run accepted");
        var rolling = new RollingPlannerDisplay {
            schema = "quadcontrol.rolling-display.v1", model = "OBSERVED_COLLINEAR_C2_ROLLING_V1",
            authority = "REFERENCE_PLANNING_ONLY", preset_only = true,
            attempts = 2, commits = 1, reference_speed_mps = .15, status = "ROLLING_SEGMENT",
        };
        Require(DisplayContract.ValidRolling(rolling), "Valid rolling display rejected");
        rolling.commits = 3;
        Require(!DisplayContract.ValidRolling(rolling), "Impossible rolling count accepted");
        rolling.commits = 1; rolling.reference_speed_mps = double.NaN;
        Require(!DisplayContract.ValidRolling(rolling), "Nonfinite rolling limit accepted");
        rolling.reference_speed_mps = .5;
        Require(!DisplayContract.ValidRolling(rolling), "Unvalidated speed displayed as rolling");
        rolling.reference_speed_mps = .15; rolling.preset_only = false;
        Require(!DisplayContract.ValidRolling(rolling), "Unvalidated task authority accepted");
        rolling.schema = "quadcontrol.rolling-display.v2";
        rolling.model = "OBSERVED_CURVED_ROLLING_EXPERIMENT_V1";
        rolling.status = "CURVE_SEGMENT"; rolling.preset_only = true;
        rolling.curve_commits = 1;
        rolling.selected_reference = new SelectedReferenceDisplay {
            start_s = 10, duration_s = 6, certificate_sha256 = new string('b', 64),
            points_enu_m = new double[75],
        };
        Require(DisplayContract.ValidRolling(rolling), "Valid curve display rejected");
        rolling.selected_reference.points_enu_m[7] = double.NaN;
        Require(!DisplayContract.ValidRolling(rolling), "Nonfinite curve vertex accepted");
        rolling.selected_reference.points_enu_m[7] = 0;
        rolling.selected_reference.certificate_sha256 = "";
        Require(!DisplayContract.ValidRolling(rolling), "Curve without certificate identity accepted");
        rolling.selected_reference.certificate_sha256 = new string('b', 64);
        rolling.model = "OBSERVED_FUTURE_JOIN_PROCESS_V1";
        rolling.reference_speed_mps = 1.0;
        Require(rolling.AsyncRolling && rolling.SpeedTier && rolling.Curved
            && DisplayContract.ValidRolling(rolling), "Async curve display rejected");
        rolling.model = "UNKNOWN_FUTURE_JOIN";
        Require(!DisplayContract.ValidRolling(rolling), "Unknown async model accepted");
        var absent = Sample("C", 0, 0, 0);
        absent.position_valid = false; absent.position_enu_m = new double[0];
        Require(DisplayContract.Validate(absent), "Absent position rejected");
        absent.position_enu_m = new double[] { 0, 0, 0 };
        Require(!DisplayContract.Validate(absent), "Fabricated absent position accepted");
        var invalid = Sample("D", 0, 0, 0); invalid.attitude_wxyz[0] = double.NaN;
        Require(!DisplayContract.Validate(invalid), "Nonfinite attitude accepted");
        int checks = 0; double maximumError = 0;
        foreach (int axis in new[] { 1, 2, 3 })
        foreach (int sign in new[] { -1, 1 })
        {
            var q = new double[4]; q[0] = Math.Sqrt(.5); q[axis] = sign*Math.Sqrt(.5);
            maximumError = Math.Max(maximumError, CheckRotation(q)); checks++;
        }
        var parser = new JavaScriptSerializer(); int frames = 0;
        foreach (string line in File.ReadLines(args[0]))
        {
            if (string.IsNullOrWhiteSpace(line)) continue;
            var data = (Dictionary<string, object>)parser.DeserializeObject(line);
            double[] p = Numbers(data["position_enu_m"]);
            double[] q = Numbers(data["attitude_wxyz"]);
            double[] mapped = DisplayContract.Position(p);
            for (int i = 0; i < 3; i++)
                Require(Math.Abs(mapped[i]-(float)mapped[i]) <= 1e-4, "Position float gate");
            maximumError = Math.Max(maximumError, CheckRotation(q));
            frames++;
        }
        Require(frames > 0, "No real artifact frames checked");
        Console.WriteLine("{\"status\":\"PASS\",\"recorded_frames\":"+frames
            +",\"axis_cases\":"+checks+",\"maximum_basis_error\":"
            +maximumError.ToString("R", CultureInfo.InvariantCulture)+"}");
        return 0;
    }
}
