"""Actual Editor buttons plus a new formal-plant flight, retaining every attempt."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import subprocess
import threading
import uuid
import zipfile
from pathlib import Path

import numpy as np

from visualization.__main__ import ViewerSession
from visualization.protocol import _check_small_world
from visualization.transport import DisplayServer

ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = ROOT / "configs/autonomy/live_mission_viewer_v1.json"
AUDIT_PROTOCOL = ROOT / "configs/autonomy/live_mission_viewer_audit_v2.json"


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def timestamp_error(actual: float, expected: float, tolerance_s: float) -> float:
    error = abs(actual - expected)
    assert math.isfinite(error) and error <= tolerance_s, "Display timestamp mismatch"
    return error


def audit(output: Path, *, archived_sources: bool = False) -> dict:
    protocol = read(output / "protocol.json")
    audit_protocol = read(AUDIT_PROTOCOL)
    assert sha(output / "protocol.json") == audit_protocol["runtime_protocol_sha256"]
    review = read(output / "runtime-source-close-review.json") if archived_sources else None
    if review:
        assert review["status"] == "PASS_SOURCE_BYTES_MATCH_AT_CLOSE_BEFORE_AUDITOR_FIX"
    verdict = read(output / "unity-live-verdict.json")
    assert verdict["status"] == "PASS" and not verdict["errors"]
    runs = {p.parent.name: (p, read(p)) for p in (output / "runs").glob("*/manifest.json")}
    assert sorted(m["status"] for _, m in runs.values()) == ["COMPLETED", "RESET_ABORTED"]
    complete = next((p, m) for p, m in runs.values() if m["status"] == "COMPLETED")
    nominal_path, nominal = complete
    physical_path = Path(nominal["live_flight_result"]["manifest"])
    physical = read(physical_path)
    assert physical["status"] == "COMPLETED" and physical["completed_landing"]
    assert physical["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    assert set(physical["accepted_controller_sources"]) == {"ESTIMATED"}
    assert physical["metrics"]["truth_fallback_count"] == 0
    baseline = read(ROOT / protocol["baseline_summary"])
    previous = next(row for row in baseline["results"] if row["id"] == protocol["case_id"])
    assert physical["state_sha256"] == previous["state_sha256"]
    assert physical["mission_physical_final"]["time_s"] == previous["sim_time_s"]
    assert sha(nominal_path.with_name("samples.csv")) == sha(physical_path.with_name("samples.csv"))
    paired_hashes = {}
    if nominal.get("clearance_execution") == "SCREENED_EXACT_CLEARANCE_V1":
        performance = read(output / "performance-protocol.json")
        assert performance["model"] == nominal["clearance_execution"]
        assert physical["known_map_protocol"]["clearance_audit_execution"] == performance["model"]
        baseline_folder = Path(performance["baseline_physical_manifest"]).parent
        for name in ("samples.csv", "trajectory.csv", "controls.jsonl", "estimation.jsonl",
                     "clearance.csv", "scenes.jsonl"):
            paired_hashes[name] = sha(physical_path.with_name(name))
            assert paired_hashes[name] == sha(baseline_folder / name), f"Changed trace: {name}"
        assert sha(ROOT / "navigation/world.py") == performance["dependencies"][
            "navigation/world.py"
        ]
    for path, manifest in runs.values():
        physics = read(next((path.parent / "flight").glob("*/manifest.json")))
        if manifest["status"] == "RESET_ABORTED":
            assert physics["status"] == "INTERRUPTED" and "ResetRun" in physics["reason"]
        assert manifest["sample_count"] == physics["sample_count"]
        if review:
            closed = review["runs"][manifest["run_id"]]
            assert closed["all_source_files_match"]
            assert closed["manifest_sha256"] == sha(path)
            assert closed["source_zip_sha256"] == sha(path.with_name("source.zip"))
        with zipfile.ZipFile(path.with_name("source.zip")) as archive:
            for relative, digest in manifest["source"]["source_sha256"].items():
                assert hashlib.sha256(archive.read(relative)).hexdigest() == digest
                if not archived_sources:
                    assert sha(ROOT / relative) == digest, f"Runtime source changed: {relative}"
    journals = {}
    for run_id, (path, _) in runs.items():
        with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
            journals[run_id] = {int(row["state_index"]): row for row in csv.DictReader(stream)}
    scenes = {json.loads(line)["sha256"] for line in
              physical_path.with_name("scenes.jsonl").read_text().splitlines()}
    count = 0
    maximum_position = maximum_angle = maximum_time = 0.0
    revisions = set()
    with (output / "unity-live-samples.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            original = journals[row["run_id"]][row["state_index"]]
            maximum_time = max(maximum_time, timestamp_error(
                row["sim_time_s"], float(original["sim_time_s"]),
                audit_protocol["maximum_timestamp_serialization_error_s"],
            ))
            p = np.array([float(original[k]) for k in ("px", "py", "pz")])
            q = np.array([float(original[k]) for k in ("qw", "qx", "qy", "qz")])
            assert np.max(np.abs(p - row["position_enu_m"])) <= 1e-12
            assert np.max(np.abs(q - row["attitude_wxyz"])) <= 1e-12
            rendered_p = np.array([row["rendered_position"][k] for k in ("x", "y", "z")])
            maximum_position = max(
                maximum_position, float(np.linalg.norm(rendered_p - p[[0, 2, 1]]))
            )
            expected = np.array([-q[1], -q[3], -q[2], q[0]])
            rendered_q = np.array([row["rendered_rotation"][k] for k in ("x", "y", "z", "w")])
            expected /= np.linalg.norm(expected)
            rendered_q /= np.linalg.norm(rendered_q)
            delta = min(
                np.linalg.norm(expected - rendered_q), np.linalg.norm(expected + rendered_q)
            )
            maximum_angle = max(maximum_angle, 4 * math.asin(min(1, delta / 2)))
            assert row["observation_source"] == "ESTIMATED" and row["tree_count"] == 17
            if row["run_id"] == nominal["run_id"]:
                assert row["world_sha256"] in scenes
                revisions.add(row["map_revision"])
            count += 1
    assert count >= protocol["minimum_display_samples"]
    assert maximum_position <= protocol["maximum_display_position_error_m"]
    assert maximum_angle <= protocol["maximum_display_attitude_error_rad"]
    assert len(revisions) >= 2
    return {
        "status": "LIVE_ESTIMATED_FOREST_VIEWER_PASS", "scope": protocol["scope"],
        "output": str(output), "unity": verdict, "physical_manifest": str(physical_path),
        "physical_state_sha256": physical["state_sha256"],
        "physical_samples": physical["sample_count"], "viewer_samples": count,
        "displayed_map_revisions": len(revisions),
        "maximum_display_position_error_m": maximum_position,
        "maximum_display_attitude_error_rad": maximum_angle,
        "maximum_timestamp_serialization_error_s": maximum_time,
        "audit_protocol_sha256": sha(AUDIT_PROTOCOL),
        "auditor_source_sha256": sha(Path(__file__)),
        "source_validation": "ARCHIVE_AND_RECORDED_CLOSE_REVIEW" if archived_sources
        else "ARCHIVE_AND_CURRENT_WORKING_TREE",
        "physical_metrics": physical["metrics"],
        "physical_final": physical["mission_physical_final"],
        "all_viewer_and_physical_pose_rows_identical": True,
        "physical_state_identical_to_previous_guarded_forest": True,
        "clearance_execution": nominal.get("clearance_execution", "LEGACY_DENSE_EXACT"),
        "complete_paired_trace_sha256": paired_hashes,
        "runtime_sources_unchanged": True,
        "screenshots": {p.name: sha(p) for p in output.glob("*.png")},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path)
    parser.add_argument("--audit-only", type=Path, help="read existing records; no new flight")
    parser.add_argument("--archived-sources", action="store_true",
                        help="verify archived runtime source plus the recorded close review")
    parser.add_argument("--screened-clearance", action="store_true")
    parser.add_argument(
        "--editor", type=Path, default=Path("E:/Unity/Editor/6000.3.15f1/Editor/Unity.exe")
    )
    args = parser.parse_args()
    if args.audit_only:
        result = audit(args.audit_only.resolve(), archived_sources=args.archived_sources)
        result["status"] = "LIVE_ESTIMATED_FOREST_VIEWER_POSTAUDIT_PASS"
        with (args.audit_only / "revised-audit-v2.json").open("x", encoding="utf-8") as stream:
            json.dump(result, stream, indent=2)
        print(json.dumps(result), flush=True)
        return
    if args.output_root is None or args.archived_sources:
        parser.error("provide --output-root, or use --audit-only with --archived-sources")
    output = args.output_root.resolve() / ("live-viewer-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(PROTOCOL.read_bytes())
    protocol = read(PROTOCOL)
    for relative, digest in protocol["dependencies"].items():
        assert sha(ROOT / relative) == digest, f"Frozen dependency changed: {relative}"
    if args.screened_clearance:
        performance_path = ROOT / "configs/autonomy/flight_performance_v1.json"
        performance = read(performance_path)
        for relative, digest in performance["dependencies"].items():
            assert sha(ROOT / relative) == digest, f"Performance dependency changed: {relative}"
        (output / "performance-protocol.json").write_bytes(performance_path.read_bytes())
    server = DisplayServer(port=0)
    server.start()
    session = ViewerSession(argparse.Namespace(
        source=None, live_mission=protocol["case_id"], autoplay=False,
        screened_clearance=args.screened_clearance,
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
               "-executeMethod", "QuadControl.Viewer.Editor.ViewerLiveMissionAcceptance.Run",
               "-quadLiveAcceptance", str(output), "-quadLivePort", str(server.port),
               "-logFile", str(output / "editor.log")]
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = 0
    print(json.dumps({"output": str(output), "port": server.port}), flush=True)
    process = None
    try:
        process = subprocess.Popen(command, startupinfo=startup)
        process.wait(timeout=protocol["editor_wall_timeout_s"])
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
            "world_identity_cache": _check_small_world.cache_info()._asdict(),
        }, indent=2))
    assert not errors and not worker.is_alive(), errors
    result = audit(output)
    (output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
