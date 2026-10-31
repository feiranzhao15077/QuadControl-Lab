using System;
using System.Collections.Concurrent;
using System.IO;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

namespace QuadControl.Viewer
{
    public sealed class ViewerConnection : IDisposable
    {
        private readonly object gate = new object();
        private readonly ConcurrentQueue<byte[]> outgoing = new ConcurrentQueue<byte[]>();
        private Thread worker;
        private TcpClient client;
        private volatile bool stopping;
        private DisplayFrame latest;
        public string Status { get; private set; } = "Offline replay";
        public string LastReply { get; private set; } = "";
        public bool Connected { get; private set; }
        public string LastRunId { get; private set; } = "";
        private volatile bool rebuildPending;
        private string rebuildRequestId, rebuildRunId;
        public bool RebuildPending => rebuildPending;
        public string RebuildReply { get; private set; } = "";
        private volatile bool taskPending;
        private string taskRequestId, taskRequestRun;
        public bool TaskPending => taskPending;
        public string TaskReply { get; private set; } = "";

        public void Connect(int port)
        {
            Dispose();
            stopping = false;
            Status = "Connecting to 127.0.0.1:" + port;
            worker = new Thread(() => Receive(port)) { IsBackground = true };
            worker.Start();
        }

        public DisplayFrame TakeLatest()
        {
            lock (gate) { DisplayFrame result = latest; latest = null; return result; }
        }

        public void Send(string action, string runId, string expectedRecordId = null)
        {
            if (!Connected || string.IsNullOrEmpty(runId) || outgoing.Count >= 16) return;
            var command = new ViewerCommand {
                action = action, run_id = runId, request_id = Guid.NewGuid().ToString("N"),
                expected_record_id = expectedRecordId,
                reason = action == "rebuild_monitor" ? "Explicit Unity Viewer request" : null
            };
            if (action == "rebuild_monitor")
            {
                if (rebuildPending) return;
                rebuildRequestId = command.request_id;
                rebuildRunId = runId;
                rebuildPending = true;
                RebuildReply = "Waiting for rebuild request acknowledgment";
            }
            outgoing.Enqueue(Encoding.UTF8.GetBytes(JsonUtility.ToJson(command)));
            LastReply = "Waiting for " + action + " acknowledgment";
        }

        public void SendMission(MissionTaskRequest mission, string runId, string expectedTaskSha)
        {
            if (!Connected || string.IsNullOrEmpty(runId) || outgoing.Count >= 16 || taskPending) return;
            taskRequestId = Guid.NewGuid().ToString("N");
            taskRequestRun = runId;
            taskPending = true;
            TaskReply = "Uploading task; awaiting server checks";
            var command = new ViewerCommand {
                action = "set_mission", run_id = runId, request_id = taskRequestId,
                expected_task_sha256 = expectedTaskSha, mission = mission,
            };
            outgoing.Enqueue(Encoding.UTF8.GetBytes(JsonUtility.ToJson(command)));
            LastReply = "Waiting for task acknowledgment";
        }

        private void ObserveTask(DisplayFrame frame)
        {
            if (!taskPending || !frame.mission_task_valid
                || !DisplayContract.ValidMissionTask(frame.mission_task)) return;
            if (frame.run_id != taskRequestRun && frame.mission_task.source_request_id == taskRequestId)
            {
                taskPending = false;
                TaskReply = frame.playback_state == "FAILED" ? "New task run failed: " + frame.reason
                    : "Task applied to new paused run; takeoff and route still require certification";
            }
        }

        private static void ReadExact(NetworkStream stream, byte[] buffer)
        {
            int offset = 0;
            while (offset < buffer.Length)
            {
                int received = stream.Read(buffer, offset, buffer.Length - offset);
                if (received == 0) throw new EndOfStreamException("Server disconnected");
                offset += received;
            }
        }

        private void Receive(int port)
        {
            try
            {
                client = new TcpClient { NoDelay = true, ReceiveTimeout = 1000, SendTimeout = 200 };
                client.Connect("127.0.0.1", port);
                Connected = true;
                Status = "Connected";
                using (NetworkStream stream = client.GetStream())
                {
                    while (!stopping)
                    {
                        while (outgoing.TryDequeue(out byte[] command))
                        {
                            byte[] header = BitConverter.GetBytes(command.Length);
                            if (BitConverter.IsLittleEndian) Array.Reverse(header);
                            stream.Write(header, 0, 4);
                            stream.Write(command, 0, command.Length);
                        }
                        if (!stream.DataAvailable)
                        {
                            if (client.Client.Poll(0, SelectMode.SelectRead)
                                && client.Client.Available == 0)
                                throw new EndOfStreamException("Server disconnected");
                            Thread.Sleep(5);
                            continue;
                        }
                        byte[] lengthBytes = new byte[4];
                        ReadExact(stream, lengthBytes);
                        if (BitConverter.IsLittleEndian) Array.Reverse(lengthBytes);
                        int length = BitConverter.ToInt32(lengthBytes, 0);
                        if (length <= 0 || length > DisplayContract.MaxPacketBytes)
                            throw new InvalidDataException("Invalid frame length");
                        byte[] data = new byte[length];
                        ReadExact(stream, data);
                        DisplayFrame frame = JsonUtility.FromJson<DisplayFrame>(Encoding.UTF8.GetString(data));
                        if (frame.kind == "ack")
                        {
                            LastReply = frame.accepted ? "Command accepted" : "Rejected: " + frame.reason;
                            if (taskPending && frame.request_id == taskRequestId && frame.run_id == taskRequestRun)
                            {
                                taskPending = frame.accepted;
                                TaskReply = frame.accepted ? "Task queued; waiting for new paused run"
                                    : "Task rejected: " + frame.reason;
                            }
                            if (frame.request_id == rebuildRequestId && frame.run_id == rebuildRunId)
                            {
                                rebuildPending = frame.accepted;
                                RebuildReply = frame.accepted
                                    ? "Request queued; awaiting monitor admission"
                                    : "Rebuild rejected: " + frame.reason;
                            }
                        }
                        else if (frame.kind == "run_status" && frame.schema == DisplayContract.Schema
                            && frame.mode == "LIVE_ESTIMATED_AUTONOMY" && frame.playback_state == "FAILED"
                            && !string.IsNullOrEmpty(frame.run_id) && frame.reason != null && frame.reason.Length <= 1000)
                        {
                            LastRunId = frame.run_id;
                            Status = "Flight failed before first commit: " + frame.reason;
                            LastReply = Status;
                            ObserveTask(frame);
                        }
                        else if (DisplayContract.Validate(frame))
                            lock (gate)
                            {
                                LastRunId = frame.run_id;
                                ObserveTask(frame);
                                latest = frame;
                                var m = frame.heading_monitor_valid ? frame.heading_monitor : null;
                                if (frame.run_id != rebuildRunId && rebuildPending)
                                { rebuildPending = false; RebuildReply = "Run changed; old request retired"; }
                                else if (m != null && frame.run_id == rebuildRunId
                                    && (m.rebuild_phase == "WARMUP" || m.rebuild_phase == "VALIDATED"
                                        || m.rebuild_phase == "REJECTED"))
                                {
                                    rebuildPending = false;
                                    RebuildReply = m.rebuild_phase == "WARMUP" ? "Rebuild started; collecting fresh data"
                                        : m.rebuild_phase == "VALIDATED" ? "Fresh monitor record checked"
                                        : "Rebuild rejected: " + m.last_rejection;
                                }
                            }
                        else throw new InvalidDataException("Rejected incompatible or invalid state");
                    }
                }
            }
            catch (Exception error)
            {
                if (!stopping) Status = "Disconnected: " + error.Message;
            }
            finally { Connected = false; client?.Close(); }
        }

        public void Dispose()
        {
            stopping = true;
            client?.Close();
            if (worker != null && worker.IsAlive) worker.Join(1200);
            worker = null;
            Connected = false;
            LastRunId = "";
            rebuildPending = false;
            rebuildRequestId = rebuildRunId = null;
            RebuildReply = "";
            taskPending = false;
            taskRequestId = taskRequestRun = null;
            TaskReply = "";
            while (outgoing.TryDequeue(out _)) { }
            lock (gate) latest = null;
        }
    }
}
