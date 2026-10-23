"""Encode actual Unity Game-view captures, retaining source-state/time provenance."""

import argparse
import csv
import hashlib
import json
import subprocess
import uuid
from pathlib import Path


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--acceptance", type=Path, required=True)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--require-complete", action="store_true")
    parser.add_argument("--ffmpeg", type=Path, help="Existing FFmpeg binary; avoids an imageio-ffmpeg dependency")
    args = parser.parse_args()
    if args.ffmpeg is not None:
        binary = args.ffmpeg.resolve()
        if not binary.is_file():
            parser.error("The supplied FFmpeg binary does not exist")
    else:
        try:
            import imageio_ffmpeg
        except ModuleNotFoundError:
            parser.error("Install imageio-ffmpeg or supply an existing binary with --ffmpeg")
        binary = Path(imageio_ffmpeg.get_ffmpeg_exe()).resolve()
    output = args.acceptance.resolve()
    metadata = output / "video-frames.jsonl"
    frames = [json.loads(line) for line in metadata.read_text(encoding="utf-8").splitlines()]
    assert len(frames) >= 10
    source_sha = sha(args.source)
    with args.source.open(newline="") as f:
        rows = {int(r["step_index"]) + 1: r for r in csv.DictReader(f)}
    previous = -1.0
    for frame in frames:
        assert frame["source_sha256"] == source_sha
        row = rows[frame["state_index"]]
        assert abs(float(row["state_time_s"]) - frame["sim_time_s"]) <= 1e-10
        assert frame["sim_time_s"] > previous
        for i, a in enumerate("xyz"):
            assert abs(frame["position_enu_m"][i] - float(row[f"position_{a}_world_m"])) <= 1e-12
        path = (output / frame["file"]).resolve()
        assert path.is_relative_to(output / "video-frames") and path.is_file()
        previous = frame["sim_time_s"]
    if args.require_complete:
        terminal = rows[frames[-1]["state_index"]]["mission_state"]
        assert terminal in {"COMPLETED", "FAILED"}
        assert all(
            row["mission_state"] == terminal
            for index, row in rows.items()
            if index >= frames[-1]["state_index"]
        )
    export = output / ("video-export-" + uuid.uuid4().hex)
    export.mkdir()
    concat = export / "video-concat.txt"
    with concat.open("x", encoding="utf-8") as f:
        for i, frame in enumerate(frames):
            duration = (
                frames[i + 1]["sim_time_s"] - frame["sim_time_s"] if i + 1 < len(frames) else 2.0
            )
            f.write("file '../" + frame["file"] + "'\n")
            f.write(f"duration {duration:.9f}\n")
        f.write("file '../" + frames[-1]["file"] + "'\n")
    target = export / "demonstration.mp4"
    assert not target.exists()
    command = [
        str(binary),
        "-hide_banner",
        "-loglevel",
        "warning",
        "-f",
        "concat",
        "-safe",
        "0",
        "-i",
        str(concat),
        "-vsync",
        "vfr",
        "-vf",
        "pad=ceil(iw/2)*2:ceil(ih/2)*2",
        "-c:v",
        "libx264",
        "-crf",
        "20",
        "-threads",
        "2",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(target),
    ]
    with (export / "video-encode.log").open("x") as log:
        result = subprocess.run(
            command, cwd=output, stdout=log, stderr=subprocess.STDOUT, check=False
        )
    assert result.returncode == 0 and target.stat().st_size > 10000
    decoded = subprocess.run(
        [str(binary), "-v", "error", "-i", str(target), "-f", "null", "-"], capture_output=True
    )
    assert decoded.returncode == 0, decoded.stderr.decode(errors="replace")
    report = {
        "status": "PASS",
        "source_csv": str(args.source.resolve()),
        "source_csv_sha256": source_sha,
        "capture_kind": "ACTUAL_UNITY_GAME_VIEW_AFTER_END_OF_FRAME",
        "capture_frames": len(frames),
        "first_source_time_s": frames[0]["sim_time_s"],
        "last_source_time_s": frames[-1]["sim_time_s"],
        "last_source_trace_time_s": float(rows[max(rows)]["state_time_s"]),
        "captured_terminal_mission_state": rows[frames[-1]["state_index"]]["mission_state"],
        "post_terminal_trace_tail_s": (
            float(rows[max(rows)]["state_time_s"]) - frames[-1]["sim_time_s"]
        ),
        "terminal_criterion": (
            "Capture through declared mission completion; any omitted trace tail "
            "must contain only the same terminal state. Full physical tail remains audited."
        ),
        "metadata_sha256": sha(metadata),
        "frame_sha256": {r["file"]: sha(output / r["file"]) for r in frames},
        "encoder": str(binary),
        "encoder_sha256": sha(binary),
        "command": command,
        "producer": str(Path(__file__).resolve()),
        "producer_sha256": sha(Path(__file__)),
        "video": str(target),
        "video_sha256": sha(target),
        "decode_check_exit_code": decoded.returncode,
    }
    with (export / "video-provenance.json").open("x") as f:
        json.dump(report, f, indent=2)
    print(json.dumps({"status": "PASS", "video": str(target), "frames": len(frames)}))


if __name__ == "__main__":
    main()
