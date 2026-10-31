"""Actual Editor task upload/lock/progress acceptance with retained formal-plant records."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import subprocess
import threading
import uuid
import zipfile
from pathlib import Path

import numpy as np

from navigation.operator_task import validate_task
from tools.audit_bootstrap import audit as bootstrap_audit
from tools.audit_mission import audit as mission_audit
from tools.audit_takeoff import audit as takeoff_audit
from visualization.__main__ import ViewerSession
from visualization.transport import DisplayServer

ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = ROOT / "configs/autonomy/operator_task_v1.json"


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def rows(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def audit(output: Path):
    p = read(output / "protocol.json")
    verdict = read(output / "unity-task-verdict.json")
    assert verdict["status"] == "PASS" and not verdict["errors"]
    manifests = [(path, read(path)) for path in (output / "runs").glob("*/manifest.json")]
    assert sorted(m["status"] for _, m in manifests) == ["COMPLETED", "RESET_ABORTED"]
    complete_path, complete = next((path, m) for path, m in manifests if m["status"] == "COMPLETED")
    physical_path = Path(complete["live_flight_result"]["manifest"])
    physical = read(physical_path)
    task = validate_task({"schema": "quadcontrol.mission-task.v1", "waypoints": [
        {"position_enu_m": point} for point in p["waypoints_enu_m"]
    ]}, start=(-5, 0, 2.5))
    selected = read(physical_path.with_name("operator-task.json"))
    assert selected["sha256"] == task.sha256
    assert selected["waypoints"] == task.payload()["waypoints"]
    assert physical["status"] == "COMPLETED" and physical["completed_landing"]
    assert physical["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    assert set(physical["accepted_controller_sources"]) == {"ESTIMATED"}
    assert physical["metrics"]["truth_fallback_count"] == 0
    final = physical["mission_physical_final"]
    assert final["contact_pad_count"] == 4 and final["maximum_rotor_speed_radps"] < 1
    assert sha(complete_path.with_name("samples.csv")) == sha(
        physical_path.with_name("samples.csv")
    )
    nav = physical["observed_navigation"]
    progress = nav["mission"]["operator_task"]
    assert progress["map_reset_count"] == progress["cumulative_budget_reset_count"] == 0
    assert nav["local_plans"] >= 2 and nav["map_revisions"] >= 2
    limits = physical["known_map_protocol"]["navigation"]
    assert nav["executed_reference_length_m"] <= limits["maximum_executed_path_m"]
    assert final["time_s"] <= limits["maximum_duration_s"]
    events = list(rows(physical_path.with_name("events.jsonl")))
    reached = [e for e in events if e["kind"] == "operator_waypoint_reached"]
    assert [e["index"] for e in reached] == [0, 1]
    assert [e["target_enu_m"] for e in reached] == p["waypoints_enu_m"]
    estimates = {
        round(e["time_s"], 9): e for e in rows(physical_path.with_name("estimation.jsonl"))
    }
    for event in reached:
        t = event["time_s"]
        assert event["source"] == "ESTIMATED" and event["task_sha256"] == task.sha256
        accepted = estimates[round(t, 9)]["estimate_state"]
        assert np.max(np.abs(np.array(accepted[:3]) - event["position_used_enu_m"])) <= 1e-12
        assert np.max(np.abs(np.array(accepted[3:6]) - event["velocity_used_enu_mps"])) <= 1e-12
        # Original navigator uses 50 accumulated 0.01 s control ticks (0.49 s span).
        for k in range(50):
            state = estimates[round(t - k * .01, 9)]["estimate_state"]
            assert np.linalg.norm(np.array(state[:3]) - event["target_enu_m"]) <= .03
            assert np.linalg.norm(state[3:6]) <= .02
    assert reached[0]["time_s"] < reached[1]["time_s"]
    all_events = [e for path, _ in manifests for e in rows(path.with_name("events.jsonl"))]
    requests = [e for e in all_events if e.get("action") == "set_mission"]
    assert any("TASK_GEOFENCE" in str(e) and not e.get("accepted") for e in requests)
    assert any("TASK_LOCKED" in str(e) and not e.get("accepted") for e in requests)
    assert any(e.get("accepted") and e.get("request_id") == selected["source_request_id"]
               for e in requests)
    journals = {}
    for path, manifest in manifests:
        physics = read(next((path.parent / "flight").glob("*/manifest.json")))
        if manifest["status"] == "RESET_ABORTED":
            assert physics["status"] == "INTERRUPTED" and physics["sample_count"] == 1
            assert "prestart operator task" in manifest["reason"]
        assert manifest["sample_count"] == physics["sample_count"]
        with zipfile.ZipFile(path.with_name("source.zip")) as archive:
            for relative, digest in manifest["source"]["source_sha256"].items():
                assert hashlib.sha256(archive.read(relative)).hexdigest() == digest
                assert sha(ROOT / relative) == digest, f"Runtime source changed: {relative}"
        with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
            journals[manifest["run_id"]] = {
                int(r["state_index"]): r for r in csv.DictReader(stream)
            }
    # Rebuild full-rate physical state digest independently from exact CSV values.
    digest = hashlib.sha256()
    for r in journals[complete["run_id"]].values():
        digest.update(np.array([float(r[k]) for k in (
            "px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz"
        )], dtype=np.float64).tobytes())
    assert digest.hexdigest() == physical["state_sha256"]
    scenes = {r["sha256"] for r in rows(physical_path.with_name("scenes.jsonl"))}
    count = 0
    max_position = max_angle = max_time = 0.0
    frames, revisions = set(), set()
    for row in rows(output / "unity-task-samples.jsonl"):
        original = journals[row["run_id"]][row["state_index"]]
        dt = abs(row["sim_time_s"] - float(original["sim_time_s"]))
        assert dt <= p["maximum_timestamp_serialization_error_s"]
        max_time = max(max_time, dt)
        position = np.array([float(original[k]) for k in ("px", "py", "pz")])
        q = np.array([float(original[k]) for k in ("qw", "qx", "qy", "qz")])
        assert np.max(np.abs(position - row["position_enu_m"])) <= 1e-12
        assert np.max(np.abs(q - row["attitude_wxyz"])) <= 1e-12
        rendered = np.array([row["rendered_position"][k] for k in ("x", "y", "z")])
        max_position = max(max_position, float(np.linalg.norm(rendered - position[[0, 2, 1]])))
        expected = np.array([-q[1], -q[3], -q[2], q[0]])
        actual = np.array([row["rendered_rotation"][k] for k in ("x", "y", "z", "w")])
        expected /= np.linalg.norm(expected)
        actual /= np.linalg.norm(actual)
        delta = min(np.linalg.norm(expected - actual), np.linalg.norm(expected + actual))
        max_angle = max(max_angle, 4 * math.asin(min(1, delta / 2)))
        assert row["observation_source"] == "ESTIMATED" and row["tree_count"] == 17
        frames.add(row["unity_frame_count"])
        if row["run_id"] == complete["run_id"]:
            assert row["task_sha256"] == task.sha256 and row["world_sha256"] in scenes
            revisions.add(row["map_revision"])
        count += 1
    assert count >= p["minimum_display_samples"] and len(frames) > 100 and len(revisions) >= 2
    assert max_position <= p["maximum_display_position_error_m"]
    assert max_angle <= p["maximum_display_attitude_error_rad"]
    replay = {"mission": mission_audit(physical_path), "takeoff": takeoff_audit(physical_path),
              "bootstrap": bootstrap_audit(physical_path)}
    return {"status": "OPERATOR_PRESTART_TASK_PASS", "scope": p["scope"], "output": str(output),
            "physical_manifest": str(physical_path), "state_sha256": physical["state_sha256"],
            "physical_samples": physical["sample_count"], "physical_final": final,
            "task": selected, "waypoints_reached": reached, "unity": verdict,
            "display_samples": count, "unique_unity_frames": len(frames),
            "maximum_display_position_error_m": max_position,
            "maximum_display_attitude_error_rad": max_angle,
            "maximum_timestamp_serialization_error_s": max_time,
            "all_viewer_and_physical_pose_rows_identical": True,
            "runtime_sources_unchanged": True, "protocol_sha256": sha(output / "protocol.json"),
            "physical_evidence_replay": replay,
            "screenshots": {path.name: sha(path) for path in output.glob("*.png")}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path)
    parser.add_argument("--audit-only", type=Path)
    parser.add_argument("--editor", type=Path,
                        default=Path("E:/Unity/Editor/6000.3.15f1/Editor/Unity.exe"))
    args = parser.parse_args()
    if args.audit_only:
        result = audit(args.audit_only.resolve())
        with (args.audit_only / "result.json").open("x", encoding="utf-8") as stream:
            json.dump(result, stream, indent=2)
        print(json.dumps(result), flush=True)
        return
    if args.output_root is None:
        parser.error("provide --output-root or --audit-only")
    output = args.output_root.resolve() / ("operator-task-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(PROTOCOL.read_bytes())
    p = read(PROTOCOL)
    for relative, digest in p["dependencies"].items():
        assert sha(ROOT / relative) == digest, f"Frozen dependency changed: {relative}"
    server = DisplayServer(port=0)
    server.start()
    session = ViewerSession(argparse.Namespace(
        source=None, live_mission=p["case_id"], autoplay=False, screened_clearance=True,
        output_root=output / "runs", duration=10, attitude_step=False, once=False,
    ), server)
    errors = []

    def run():
        try:
            session.run()
        except KeyboardInterrupt:
            pass
        except Exception as error:
            errors.append(repr(error))

    worker = threading.Thread(target=run, daemon=True)
    worker.start()
    command = [str(args.editor), "-projectPath", str(ROOT / "unity/QuadControlViewer"),
               "-executeMethod", "QuadControl.Viewer.Editor.ViewerTaskAcceptance.Run",
               "-quadTaskAcceptance", str(output), "-quadLivePort", str(server.port),
               "-logFile", str(output / "editor.log")]
    env = dict(os.environ)
    for key in ("SSL_CERT_FILE", "__CONDA_OPENSSL_CERT_FILE_SET"):
        env.pop(key, None)
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = 0
    print(json.dumps({"output": str(output), "port": server.port}), flush=True)
    process = None
    try:
        process = subprocess.Popen(command, startupinfo=startup, env=env)
        process.wait(timeout=p["editor_wall_timeout_s"])
        assert process.returncode == 0, f"Unity exit {process.returncode}; evidence: {output}"
    finally:
        if process is not None and process.poll() is None:
            process.terminate()  # Only this exact owned acceptance process.
            process.wait(timeout=10)
        session.stop.set()
        worker.join(10)
        server.close()
        (output / "orchestration.json").write_text(json.dumps({
            "errors": errors, "session_stopped": not worker.is_alive(),
            "unity_exit_code": process.returncode if process is not None else None,
        }, indent=2))
    assert not errors and not worker.is_alive(), errors
    result = audit(output)
    (output / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
