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

        public void Send(string action, string runId)
        {
            if (!Connected || string.IsNullOrEmpty(runId) || outgoing.Count >= 16) return;
            var command = new ViewerCommand {
                action = action, run_id = runId, request_id = Guid.NewGuid().ToString("N")
            };
            outgoing.Enqueue(Encoding.UTF8.GetBytes(JsonUtility.ToJson(command)));
            LastReply = "Waiting for " + action + " acknowledgment";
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
                            LastReply = frame.accepted ? "Command accepted" : "Rejected: " + frame.reason;
                        else if (DisplayContract.Validate(frame))
                            lock (gate) latest = frame;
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
            while (outgoing.TryDequeue(out _)) { }
            lock (gate) latest = null;
        }
    }
}
