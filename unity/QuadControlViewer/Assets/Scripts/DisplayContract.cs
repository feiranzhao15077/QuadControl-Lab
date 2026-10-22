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
    }

    [Serializable]
    public sealed class ViewerCommand
    {
        public string schema = DisplayContract.Schema;
        public string kind = "command";
        public string run_id;
        public string request_id;
        public string action;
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
            double norm = 0;
            foreach (double value in frame.attitude_wxyz) norm += value * value;
            return Math.Abs(Math.Sqrt(norm) - 1) <= 1e-6;
        }

        public static double[] Position(double[] enu)
        {
            return new[] { enu[0], enu[2], enu[1] };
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
