using System;
using System.Collections;
using System.IO;
using System.Text;
using UnityEngine;

namespace QuadControl.Viewer
{
    // Optional acceptance-only capture of the actual rendered Game view.
    public sealed class AcceptanceVideoCapture : MonoBehaviour
    {
        [Serializable] private sealed class FrameInfo
        {
            public string file, run_id, source_sha256;
            public long state_index;
            public double sim_time_s;
            public double[] position_enu_m, attitude_wxyz;
        }
        private Func<DisplayFrame> readFrame;
        private string folder;
        private StreamWriter log;
        private int count;
        private long lastIndex = -1;
        private double nextCapture;
        private bool finished;

        public void Begin(string output, Func<DisplayFrame> source)
        {
            folder = Path.Combine(output, "video-frames");
            Directory.CreateDirectory(folder);
            log = new StreamWriter(Path.Combine(output, "video-frames.jsonl"), false, new UTF8Encoding(false));
            readFrame = source;
            StartCoroutine(Capture());
        }

        public void Finish() { finished = true; }

        private IEnumerator Capture()
        {
            while (true)
            {
                yield return new WaitForEndOfFrame();
                DisplayFrame frame = readFrame();
                bool changed = frame != null && frame.state_index != lastIndex;
                if (changed && (Time.realtimeSinceStartupAsDouble >= nextCapture || finished))
                {
                    Texture2D texture = ScreenCapture.CaptureScreenshotAsTexture();
                    string name = count.ToString("D6") + ".png";
                    File.WriteAllBytes(Path.Combine(folder, name), texture.EncodeToPNG());
                    Destroy(texture);
                    log.WriteLine(JsonUtility.ToJson(new FrameInfo {
                        file = "video-frames/" + name, run_id = frame.run_id,
                        state_index = frame.state_index, sim_time_s = frame.sim_time_s,
                        source_sha256 = frame.source_sha256,
                        position_enu_m = frame.position_enu_m, attitude_wxyz = frame.attitude_wxyz
                    }));
                    log.Flush();
                    count++; lastIndex = frame.state_index;
                    nextCapture = Time.realtimeSinceStartupAsDouble + .25;
                }
                if (finished) break;
            }
            log.Dispose(); log = null;
        }

        private void OnDestroy() { log?.Dispose(); }
    }
}

