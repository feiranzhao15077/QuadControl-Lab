"""Actual Unity curve-mode acceptance and wall-clock Game view capture."""

import argparse
import csv
import hashlib
import json
import math
import os
import subprocess
import threading
import traceback
import uuid
import zipfile
from bisect import bisect_right
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial

from tools.accept_curve_flight import LIMITS
from tools.accept_curve_coverage import audit_reference, write
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import audit_physics, source_check
from tools.audit_curve_certificate import power_matrix
from visualization.__main__ import ROOT, ViewerSession
from visualization.journal import source_snapshot
from visualization.transport import DisplayServer

SPEC = ROOT / "configs/autonomy/curve_viewer_v1.json"


def baseline(spec):
    frozen = spec["baseline"]
    path = Path(frozen["manifest"])
    assert sha(path) == frozen["manifest_sha256"]
    assert sha(path.with_name("samples.csv")) == frozen["samples_sha256"]
    manifest = read(path)
    assert manifest["status"] == "COMPLETED" and manifest["state_sha256"] == frozen["state_sha256"]
    return manifest


def reference_from_event(event):
    if event["kind"] == "curve_plan_committed":
        proof = event["proof"]
        coeff = power_matrix(5) @ np.array(proof["controls_enu_m"])
        points = np.column_stack([Polynomial(axis)(np.linspace(0, 1, 25)) for axis in coeff.T])
        return proof["duration_s"], proof["certificate_sha256"], points
    start = np.array(event["start_enu_m"])
    delta = np.array(event["target_enu_m"]) - start
    distance = float(np.linalg.norm(delta))
    if event["kind"] == "rolling_plan_committed":
        duration, scalar = event["duration_s"], event["coefficients"]
    else:
        duration = max(1., 1.875 * distance / LIMITS["speed_mps"],
                       math.sqrt((10 / math.sqrt(3)) * distance / LIMITS["acceleration_mps2"]),
                       (60 * distance / LIMITS["jerk_mps3"]) ** (1 / 3))
        duration = math.ceil(duration / .05) * .05
        scalar = [0., 0., 0., 10 * distance, -15 * distance, 6 * distance]
    points = start + Polynomial(scalar)(np.linspace(0, 1, 25))[:, None] * delta / distance
    return duration, "", points


def samples(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return {int(row["state_index"]): row for row in csv.DictReader(stream)}


def source_pose(frame, sample):
    position = np.array([float(sample[k]) for k in ("px", "py", "pz")])
    attitude = np.array([float(sample[k]) for k in ("qw", "qx", "qy", "qz")])
    time_error = abs(frame["sim_time_s"] - float(sample["sim_time_s"]))
    assert time_error <= 1e-12
    assert np.max(np.abs(position - frame["position_enu_m"])) <= 1e-12
    assert np.max(np.abs(attitude - frame["attitude_wxyz"])) <= 1e-12
    return position, attitude, time_error


def unity_vector(record, axes="xyz"):
    return np.array([record[key] for key in axes])


def verify_recorded_source(output):
    snapshot = read(output / "source.json")
    auditor = Path(__file__).resolve().relative_to(ROOT).as_posix()
    with zipfile.ZipFile(output / "source.zip") as archive:
        for relative, digest in snapshot["source_sha256"].items():
            assert hashlib.sha256(archive.read(relative)).hexdigest() == digest
            if relative != auditor:
                assert sha(ROOT / relative) == digest, f"Recorded source differs at {relative}"
    return snapshot["source_sha256"][auditor]


def audit(output, spec):
    verdict = read(output / "unity-live-verdict.json")
    assert verdict["status"] == "PASS" and not verdict["errors"]
    runs = [(p, read(p)) for p in (output / "runs").glob("*/manifest.json")]
    assert sorted(m["status"] for _, m in runs) == ["COMPLETED", "RESET_ABORTED"]
    journals = {}
    for path, run in runs:
        physical = next((path.parent / "flight").glob("*/manifest.json"))
        m = read(physical)
        assert m["sample_count"] == run["sample_count"]
        assert run["rolling_curve"] and not run["rolling_straight"]
        if run["status"] == "RESET_ABORTED":
            assert m["status"] == "INTERRUPTED"
        else:
            complete, physical_path = run, physical
        assert sha(path.with_name("samples.csv")) == sha(physical.with_name("samples.csv"))
        journals[run["run_id"]] = samples(path.with_name("samples.csv"))
    m = read(physical_path)
    original = baseline(spec)
    for key in ("state_sha256", "sample_count", "mission_physical_final", "final_state", "metrics",
                "continuous_audit", "estimation_metrics", "covariance_minimum_eigenvalue"):
        assert m[key] == original[key], f"Historical curve baseline differs at {key}"
    assert sha(physical_path.with_name("samples.csv")) == spec["baseline"]["samples_sha256"]
    physical_audits = audit_physics(physical_path)
    references = audit_reference(physical_path, {"minimum_curve_commits": 4, "deny_curves": False}, {}, m)
    events = list(rows(physical_path.with_name("events.jsonl")))
    kinds = {"certified_local_plan", "rolling_plan_committed", "curve_plan_committed"}
    plans = {e["time_s"]: (e["kind"], *reference_from_event(e))
             for e in events if e["kind"] in kinds}
    starts = sorted(plans)
    attempt_times = sorted(e["time_s"] for e in events if e["kind"] == "rolling_attempt")
    curves = sorted(t for t in starts if plans[t][0] == "curve_plan_committed")
    straight = sorted(t for t in starts if plans[t][0] == "rolling_plan_committed")
    scene_hashes = {e["sha256"] for e in rows(physical_path.with_name("scenes.jsonl"))}
    count, max_p, max_q, max_t, max_line = 0, 0., 0., 0., 0.
    seen_curves, modes = set(), set()
    last_frame, first_running, last_running = -1, None, None
    for frame in rows(output / "unity-live-samples.jsonl"):
        sample = journals[frame["run_id"]][frame["state_index"]]
        p, q, dt = source_pose(frame, sample)
        max_t = max(max_t, dt)
        expected = np.array([-q[1], -q[3], -q[2], q[0]])
        rq = unity_vector(frame["rendered_rotation"], "xyzw")
        rq /= np.linalg.norm(rq)
        expected /= np.linalg.norm(expected)
        delta = min(np.linalg.norm(rq - expected), np.linalg.norm(rq + expected))
        max_q = max(max_q, 4 * math.asin(min(1, delta / 2)))
        max_p = max(max_p, float(np.linalg.norm(unity_vector(frame["rendered_position"]) - p[[0, 2, 1]])))
        assert frame["observation_source"] == "ESTIMATED" and frame["tree_count"] == 17
        assert frame["unity_frame_count"] >= last_frame
        last_frame = frame["unity_frame_count"]
        count += 1
        if frame["run_id"] != complete["run_id"]:
            continue
        assert frame["world_sha256"] in scene_hashes
        if frame["playback_state"] == "RUNNING":
            first_running = first_running or frame
            last_running = frame
        cutoff = frame["sim_time_s"] - .001 + 1e-10
        assert frame["rolling_attempts"] == bisect_right(attempt_times, cutoff)
        assert frame["curve_commits"] == bisect_right(curves, cutoff)
        assert frame["straight_commits"] == bisect_right(straight, cutoff)
        assert frame["rolling_commits"] == frame["curve_commits"] + frame["straight_commits"]
        selected = frame.get("selected_reference") or {}
        points = selected.get("points_enu_m") or []
        assert frame["following"]
        rendered = frame["rendered_reference"]
        assert len(rendered) * 3 == len(points)
        if not points:
            continue
        start = starts[bisect_right(starts, cutoff) - 1]
        kind, duration, identity, expected_points = plans[start]
        assert abs(selected["start_s"] - start) <= 1e-12
        assert abs(selected["duration_s"] - duration) <= 1e-12
        assert (selected["certificate_sha256"] or "") == identity
        expected_status = {"curve_plan_committed": "CURVE_SEGMENT",
                           "rolling_plan_committed": "ROLLING_SEGMENT",
                           "certified_local_plan": "STOP_TO_STOP_SEGMENT"}[kind]
        assert frame["rolling_status"] == expected_status
        modes.add(expected_status)
        if identity:
            seen_curves.add(identity)
        points = np.array(points).reshape(-1, 3)
        assert np.max(np.abs(expected_points - points)) <= 1e-10
        unity_points = np.array([unity_vector(vertex) for vertex in rendered])
        max_line = max(max_line, float(np.max(np.abs(unity_points - points[:, [0, 2, 1]]))))
    assert count >= spec["minimum_display_samples"]
    assert max_p <= 1e-4 and max_q <= 1e-4 and max_line <= 1e-4
    assert len(seen_curves) == len(curves) == 4 and len(modes) == 3
    assert last_running["unity_frame_count"] > first_running["unity_frame_count"]
    return {"status": "PASS", "physical_manifest": str(physical_path),
            "state_sha256": m["state_sha256"], "samples": m["sample_count"],
            "samples_sha256": m["samples_sha256"], "sim_time_s": m["mission_physical_final"]["time_s"],
            "curve_commits": len(curves), "straight_commits": len(straight),
            "display_samples": count, "displayed_curve_certificates": sorted(seen_curves),
            "maximum_display_position_error_m": max_p, "maximum_display_attitude_error_rad": max_q,
            "maximum_timestamp_serialization_error_s": max_t, "maximum_reference_vertex_error_m": max_line,
            "physical_audits": physical_audits, "reference_audit": references, "unity": verdict,
            "screenshots": {p.name: sha(p) for p in output.glob("*.png")}}, complete, journals[complete["run_id"]]


def encode_clip(output, complete, committed, ffmpeg):
    metadata = output / "video-frames.jsonl"
    frames = list(rows(metadata))
    assert len(frames) >= 40
    assert frames[0]["sim_time_s"] <= 47 and frames[-1]["sim_time_s"] >= 56
    file_hashes = {}
    durations = [b["wall_time_s"] - a["wall_time_s"] for a, b in zip(frames, frames[1:])]
    assert all(delta > 0 for delta in durations)
    with (output / "video-concat.txt").open("x", encoding="utf-8") as stream:
        for i, frame in enumerate(frames):
            assert frame["run_id"] == complete["run_id"]
            assert frame["source_sha256"] == complete["configuration_sha256"]
            source_pose(frame, committed[frame["state_index"]])
            path = (output / frame["file"]).resolve()
            assert path.is_relative_to(output / "video-frames") and path.is_file()
            file_hashes[frame["file"]] = sha(path)
            stream.write(f"file '{frame['file']}'\n")
            if i < len(durations):
                stream.write(f"duration {durations[i]:.9f}\n")
    target = output / "curve-live-wall-clock.mp4"
    command = [str(ffmpeg), "-hide_banner", "-loglevel", "warning", "-f", "concat", "-safe", "0",
               "-i", "video-concat.txt", "-vf", "fps=25,pad=ceil(iw/2)*2:ceil(ih/2)*2",
               "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-threads", "2",
               "-movflags", "+faststart", target.name]
    with (output / "video-encode.log").open("x") as log:
        subprocess.run(command, cwd=output, stdout=log, stderr=subprocess.STDOUT, check=True)
    subprocess.run([str(ffmpeg), "-v", "error", "-i", str(target), "-f", "null", "-"], check=True)
    assert target.stat().st_size > 10000
    provenance = {"video": str(target), "video_sha256": sha(target),
                  "kind": "ACTUAL_LIVE_UNITY_GAME_VIEW_AT_1X_CAPTURE_WALL_TIME",
                  "run_id": complete["run_id"], "first_sim_time_s": frames[0]["sim_time_s"],
                  "last_sim_time_s": frames[-1]["sim_time_s"],
                  "capture_wall_duration_s": sum(durations), "captured_frames": len(frames),
                  "metadata_sha256": sha(metadata), "frame_sha256": file_hashes,
                  "encoder_sha256": sha(ffmpeg), "command": command}
    write(output / "video-provenance.json", provenance)
    return {key: value for key, value in provenance.items() if key != "frame_sha256"}


def run_editor(output, spec, editor):
    server = DisplayServer(port=0)
    server.start()
    session = ViewerSession(argparse.Namespace(
        source=None, live_mission="forest_l2_medium", rolling_curve=True, autoplay=False,
        output_root=output / "runs", duration=10, attitude_step=False, once=False,
    ), server)
    errors = []

    def work():
        try:
            session.run()
        except KeyboardInterrupt:
            pass
        except Exception:
            errors.append(traceback.format_exc())

    thread = threading.Thread(target=work, daemon=True)
    thread.start()
    command = [str(editor), "-projectPath", str(ROOT / "unity/QuadControlViewer"), "-executeMethod",
               "QuadControl.Viewer.Editor.ViewerRollingAcceptance.Run", "-quadLiveAcceptance",
               str(output), "-quadCurveAcceptance", "-quadLivePort", str(server.port),
               "-logFile", str(output / "editor.log")]
    env = dict(os.environ)
    for key in ("SSL_CERT_FILE", "__CONDA_OPENSSL_CERT_FILE_SET"):
        env.pop(key, None)
    print(json.dumps({"output": str(output), "port": server.port}), flush=True)
    proc = None
    try:
        proc = subprocess.Popen(command, env=env)
        proc.wait(timeout=spec["editor_wall_timeout_s"])
        assert proc.returncode == 0, f"Editor exit {proc.returncode}; evidence: {output}"
    finally:
        if proc is not None and proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=10)
        session.stop.set()
        thread.join(10)
        server.close()
        write(output / "orchestration.json", {
            "errors": errors, "session_stopped": not thread.is_alive(),
            "unity_exit_code": proc.returncode if proc else None,
        })
    assert not errors and not thread.is_alive(), errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--output-root", type=Path)
    mode.add_argument("--audit-only", type=Path, help="Audit a recorded Editor run without flying again")
    parser.add_argument("--editor", default=Path("E:/Unity/Editor/6000.3.15f1/Editor/Unity.exe"), type=Path)
    parser.add_argument("--ffmpeg", required=True, type=Path)
    args = parser.parse_args()
    assert args.ffmpeg.is_file()
    if args.audit_only:
        output = args.audit_only.resolve()
        spec = read(output / "protocol.json")
        source = read(output / "source.json")
        recorded_auditor = verify_recorded_source(output)
    else:
        assert args.editor.is_file()
        spec = read(SPEC)
        baseline(spec)
        output = args.output_root.resolve() / ("curve-viewer-" + uuid.uuid4().hex)
        output.mkdir(parents=True, exist_ok=False)
        (output / "protocol.json").write_bytes(SPEC.read_bytes())
        source = source_snapshot(ROOT, output / "source.zip")
        write(output / "source.json", source)
        recorded_auditor = sha(Path(__file__))
    audit_id = "reaudit-" + uuid.uuid4().hex if args.audit_only else "acceptance"
    try:
        if not args.audit_only:
            run_editor(output, spec, args.editor.resolve())
            source_check(output)
        report, complete, committed = audit(output, spec)
        report["video"] = encode_clip(output, complete, committed, args.ffmpeg.resolve())
    except BaseException:
        (output / (audit_id + "-error.txt")).write_text(traceback.format_exc(), encoding="utf-8")
        raise
    report.update(output=str(output), protocol_sha256=sha(output / "protocol.json"),
                  source_zip_sha256=sha(output / "source.zip"), source_commit=source["base_commit"],
                  audit_id=audit_id, auditor_sha256=sha(Path(__file__)),
                  recorded_auditor_sha256=recorded_auditor)
    write(output / "result.json", report)
    print(json.dumps({"status": report["status"], "output": str(output)}), flush=True)


if __name__ == "__main__":
    main()
