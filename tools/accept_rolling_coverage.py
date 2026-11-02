"""Declared two-worker coverage and actual optional live rolling Editor acceptance."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import subprocess
import sys
import threading
import time
import traceback
import uuid
import zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from navigation.benchmark import run_scenario
from navigation.guarded_forest_development import configuration
from navigation.rolling_coverage import SPEC, CoverageMission
from navigation.rolling_forest import ROOT
from tools.accept_rolling import closed_evidence, read, replay_rolling, rows, sha
from tools.audit_bootstrap import audit as bootstrap_audit
from tools.audit_mission import audit as mission_audit
from tools.audit_takeoff import audit as takeoff_audit
from visualization.__main__ import ViewerSession
from visualization.journal import source_snapshot
from visualization.transport import DisplayServer


def source_check(directory):
    snapshot = read(directory / "source.json")
    with zipfile.ZipFile(directory / "source.zip") as archive:
        for relative, digest in snapshot["source_sha256"].items():
            assert hashlib.sha256(archive.read(relative)).hexdigest() == digest
            assert sha(ROOT / relative) == digest, f"Source changed: {relative}"


def audit_corners(path):
    m = read(path)
    limits = {**m["protocol"]["reference_limits"],
              **m["known_map_protocol"]["reference_limit_overrides"]}
    events = list(rows(path.with_name("events.jsonl")))
    previous = None
    corners = []
    for e in events:
        if e["kind"] not in {"certified_local_plan", "rolling_plan_committed"}:
            continue
        start, end = np.array(e["start_enu_m"]), np.array(e["target_enu_m"])
        d = float(np.linalg.norm(end - start))
        direction = (end - start) / d
        if e["kind"] == "certified_local_plan":
            if previous and float(previous[0] @ direction) < 1 - 1e-9:
                hold = e["time_s"] - previous[1]
                assert hold >= m["known_map_protocol"]["navigation"]["minimum_hold_s"] - 1e-9
                corners.append({"time_s": e["time_s"], "hold_s": hold})
            duration = max(1., 1.875 * d / limits["speed_mps"],
                           ((10 / np.sqrt(3)) * d / limits["acceleration_mps2"]) ** .5,
                           (60 * d / limits["jerk_mps3"]) ** (1 / 3))
            duration = math.ceil(duration / .05) * .05
        else:
            duration = e["duration_s"]
        previous = (direction, e["time_s"] + duration)
    wanted = {round(e["time_s"], 9) for e in corners}
    estimates = {round(e["time_s"], 9): e["estimate_state"]
                 for e in rows(path.with_name("estimation.jsonl"))
                 if round(e["time_s"], 9) in wanted}
    for corner in corners:
        speed = float(np.linalg.norm(estimates[round(corner["time_s"], 9)][3:6]))
        assert speed <= m["known_map_protocol"]["navigation"]["settled_speed_mps"]
        corner["accepted_speed_mps"] = speed
    return corners


def audit_physics(path):
    m = read(path)
    assert m["status"] == "COMPLETED" and m["completed_landing"]
    assert m["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    assert set(m["accepted_controller_sources"]) == {"ESTIMATED"}
    assert m["metrics"]["truth_fallback_count"] == 0
    assert m["mission_physical_final"]["contact_pad_count"] == 4
    assert m["mission_physical_final"]["maximum_rotor_speed_radps"] < 1
    gates = {**m["protocol"]["gates"], **m["estimated_protocol"]["gates"]}
    for key, value in m["metrics"].items():
        if key in gates:
            assert value <= gates[key] + 1e-10, (key, value, gates[key])
    digest, count = hashlib.sha256(), 0
    with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            count += 1
            assert int(row["state_index"]) == count and row["observation_source"] == "ESTIMATED"
            digest.update(np.array([float(row[k]) for k in (
                "px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz"
            )], dtype=np.float64).tobytes())
    assert count == m["sample_count"] and digest.hexdigest() == m["state_sha256"]
    return {"mission": mission_audit(path),
            "takeoff": closed_evidence(path, "takeoff-schedule-evidence.json", takeoff_audit),
            "bootstrap": closed_evidence(path, "bootstrap-proof-audit.json", bootstrap_audit)}


def audit_coverage(output):
    spec = read(output / "protocol.json")
    source_check(output)
    results = []
    for task in spec["tasks"]:
        path = Path(read(output / task["id"] / "trial.json")["manifest"])
        m = read(path)
        original = configuration(task["base_case_id"])[2]
        p = m["known_map_protocol"]
        changes = sorted(k for k in set(p) | set(original) if p.get(k) != original.get(k))
        assert changes == ["clearance_audit_execution", "protocol_id", "reachable",
                           "rolling_coverage"]
        audits = audit_physics(path)
        if task.get("deny_extensions"):
            assert m["observed_navigation"]["rolling"]["commits"] == 0
            assert m["observed_navigation"]["rolling"]["attempts"] >= 1
            baseline_path = Path(spec["denied_baseline_manifest"])
            assert sha(baseline_path) == spec["denied_baseline_manifest_sha256"]
            assert m["state_sha256"] == read(baseline_path)["state_sha256"]
            assert sha(path.with_name("samples.csv")) == sha(baseline_path.with_name("samples.csv"))
            proof = {"denied_extension_fallback_identical_to_original": True}
        else:
            proof = replay_rolling(path, {"speed_mps": .15, "acceleration_mps2": .15,
                                          "jerk_mps3": .3})
        corners = audit_corners(path)
        results.append({"id": task["id"], "status": "PASS", "manifest": str(path),
                        "state_sha256": m["state_sha256"], "samples": m["sample_count"],
                        "physical_final": m["mission_physical_final"], "metrics": m["metrics"],
                        "rolling": m["observed_navigation"]["rolling"], "corners": corners,
                        "proof": proof, "audits": audits})
    assert sum(len(r["corners"]) for r in results) >= 1
    return {"status": "ROLLING_COVERAGE_PASS", "results": results,
            "source_zip_sha256": sha(output / "source.zip"), "runtime_sources_unchanged": True}


def trial(task_id, output):
    mission = CoverageMission(task_id)
    started = time.perf_counter()
    try:
        run_scenario(task_id, estimated=True, mission=mission, output_root=output / "flight",
                     measurement_noise=mission.protocol["measurement_noise"])
    except BaseException:
        (output / "exception.txt").write_text(traceback.format_exc())
    paths = list((output / "flight").glob("*/manifest.json"))
    assert len(paths) == 1
    result = {"id": task_id, "manifest": str(paths[0]), "wall_s": time.perf_counter() - started,
              "physical_status": read(paths[0])["status"]}
    (output / "trial.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)


def startup():
    info = subprocess.STARTUPINFO()
    info.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    info.wShowWindow = 0
    return info


def child(task, output):
    folder = output / task["id"]
    folder.mkdir()
    with (folder / "process.log").open("w", encoding="utf-8") as log:
        proc = subprocess.Popen([sys.executable, "-m", "tools.accept_rolling_coverage", "--trial",
                                 task["id"], "--trial-output", str(folder)], cwd=ROOT,
                                startupinfo=startup(), stdout=log, stderr=subprocess.STDOUT)
        try:
            code = proc.wait(timeout=1800)
        finally:
            if proc.poll() is None:
                proc.terminate()  # Only this exact owned trial process.
                proc.wait(timeout=10)
    assert code == 0, f"Trial process failed: {folder}"
    result = read(folder / "trial.json")
    print(json.dumps(result), flush=True)
    return result


def audit_viewer(output, spec):
    verdict = read(output / "unity-live-verdict.json")
    assert verdict["status"] == "PASS" and not verdict["errors"]
    runs = [(p, read(p)) for p in (output / "runs").glob("*/manifest.json")]
    assert sorted(m["status"] for _, m in runs) == ["COMPLETED", "RESET_ABORTED"]
    path, complete = next((p, m) for p, m in runs if m["status"] == "COMPLETED")
    physical_path = Path(complete["live_flight_result"]["manifest"])
    m = read(physical_path)
    baseline = Path(spec["live_baseline_manifest"])
    assert sha(baseline) == spec["live_baseline_manifest_sha256"]
    assert m["state_sha256"] == read(baseline)["state_sha256"]
    assert sha(physical_path.with_name("samples.csv")) == sha(baseline.with_name("samples.csv"))
    assert sha(path.with_name("samples.csv")) == sha(physical_path.with_name("samples.csv"))
    audits = audit_physics(physical_path)
    joins = replay_rolling(physical_path, {"speed_mps": .15, "acceleration_mps2": .15,
                                         "jerk_mps3": .3})
    journals = {}
    for p, manifest in runs:
        physics = read(next((p.parent / "flight").glob("*/manifest.json")))
        if manifest["status"] == "RESET_ABORTED":
            assert physics["status"] == "INTERRUPTED"
        assert physics["sample_count"] == manifest["sample_count"]
        snapshot = manifest["source"]
        with zipfile.ZipFile(p.with_name("source.zip")) as archive:
            for relative, digest in snapshot["source_sha256"].items():
                assert hashlib.sha256(archive.read(relative)).hexdigest() == digest
                assert sha(ROOT / relative) == digest
        with p.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
            journals[manifest["run_id"]] = {
                int(r["state_index"]): r for r in csv.DictReader(stream)
            }
    events = list(rows(physical_path.with_name("events.jsonl")))
    attempts = [e for e in events if e["kind"] == "rolling_attempt"]
    commits = [e for e in events if e["kind"] == "rolling_plan_committed"]
    scenes = {e["sha256"] for e in rows(physical_path.with_name("scenes.jsonl"))}
    count, max_p, max_q, max_t = 0, 0., 0., 0.
    for r in rows(output / "unity-live-samples.jsonl"):
        original = journals[r["run_id"]][r["state_index"]]
        dt = abs(r["sim_time_s"] - float(original["sim_time_s"]))
        assert dt <= spec["maximum_timestamp_serialization_error_s"]
        max_t = max(max_t, dt)
        p = np.array([float(original[k]) for k in ("px", "py", "pz")])
        q = np.array([float(original[k]) for k in ("qw", "qx", "qy", "qz")])
        assert np.max(np.abs(p - r["position_enu_m"])) <= 1e-12
        assert np.max(np.abs(q - r["attitude_wxyz"])) <= 1e-12
        rp = np.array([r["rendered_position"][k] for k in ("x", "y", "z")])
        rq = np.array([r["rendered_rotation"][k] for k in ("x", "y", "z", "w")])
        expected = np.array([-q[1], -q[3], -q[2], q[0]])
        rq /= np.linalg.norm(rq)
        expected /= np.linalg.norm(expected)
        delta = min(np.linalg.norm(rq - expected), np.linalg.norm(rq + expected))
        max_p = max(max_p, float(np.linalg.norm(rp - p[[0, 2, 1]])))
        max_q = max(max_q, 4 * math.asin(min(1, delta / 2)))
        assert r["observation_source"] == "ESTIMATED" and r["tree_count"] == 17
        if r["run_id"] == complete["run_id"]:
            assert r["world_sha256"] in scenes
            cutoff = r["sim_time_s"] - .001 + 1e-10
            assert r["rolling_attempts"] == sum(e["time_s"] <= cutoff for e in attempts)
            assert r["rolling_commits"] == sum(e["time_s"] <= cutoff for e in commits)
        count += 1
    assert count >= spec["minimum_display_samples"]
    assert max_p <= spec["maximum_display_position_error_m"]
    assert max_q <= spec["maximum_display_attitude_error_rad"]
    return {"status": "LIVE_ROLLING_EDITOR_PASS", "unity": verdict,
            "physical_manifest": str(physical_path), "state_sha256": m["state_sha256"],
            "samples": m["sample_count"], "display_samples": count,
            "maximum_display_position_error_m": max_p, "maximum_display_attitude_error_rad": max_q,
            "maximum_timestamp_serialization_error_s": max_t, "audits": audits, "joins": joins,
            "screenshots": {p.name: sha(p) for p in output.glob("*.png")}}


def run_viewer(output, spec):
    output.mkdir(exist_ok=False)
    server = DisplayServer(port=0)
    server.start()
    session = ViewerSession(argparse.Namespace(
        source=None, live_mission="forest_l2_medium", rolling_straight=True, autoplay=False,
        screened_clearance=True, output_root=output / "runs", duration=10,
        attitude_step=False, once=False,
    ), server)
    errors = []

    def work():
        try:
            session.run()
        except KeyboardInterrupt:
            pass
        except Exception as error:
            errors.append(repr(error))

    thread = threading.Thread(target=work, daemon=True)
    thread.start()
    command = ["E:/Unity/Editor/6000.3.15f1/Editor/Unity.exe", "-projectPath",
               str(ROOT / "unity/QuadControlViewer"), "-executeMethod",
               "QuadControl.Viewer.Editor.ViewerRollingAcceptance.Run", "-quadLiveAcceptance",
               str(output), "-quadLivePort", str(server.port), "-logFile",
               str(output / "editor.log")]
    env = dict(os.environ)
    for key in ("SSL_CERT_FILE", "__CONDA_OPENSSL_CERT_FILE_SET"):
        env.pop(key, None)
    print(json.dumps({"viewer_output": str(output), "port": server.port}), flush=True)
    proc = None
    try:
        proc = subprocess.Popen(command, startupinfo=startup(), env=env)
        proc.wait(timeout=spec["editor_wall_timeout_s"])
        assert proc.returncode == 0, f"Editor exit {proc.returncode}; evidence: {output}"
    finally:
        if proc is not None and proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=10)
        session.stop.set()
        thread.join(10)
        server.close()
        (output / "orchestration.json").write_text(json.dumps({
            "errors": errors, "session_stopped": not thread.is_alive(),
            "unity_exit_code": proc.returncode if proc else None,
        }, indent=2))
    assert not errors and not thread.is_alive(), errors
    result = audit_viewer(output, spec)
    (output / "result.json").write_text(json.dumps(result, indent=2))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path)
    parser.add_argument("--coverage-only", action="store_true")
    parser.add_argument("--viewer-only", type=Path)
    parser.add_argument("--audit-only", type=Path)
    parser.add_argument("--trial")
    parser.add_argument("--trial-output", type=Path)
    args = parser.parse_args()
    if args.trial:
        trial(args.trial, args.trial_output)
        return
    if args.audit_only:
        result = audit_coverage(args.audit_only)
        print(json.dumps(result), flush=True)
        return
    if args.viewer_only:
        output = args.viewer_only.resolve()
        assert read(output / "coverage-result.json")["status"] == "ROLLING_COVERAGE_PASS"
        source_check(output)
        result = run_viewer(output / ("viewer-" + uuid.uuid4().hex), read(output / "protocol.json"))
        print(json.dumps(result), flush=True)
        return
    if args.output_root is None:
        parser.error("provide --output-root, --viewer-only, or --audit-only")
    output = args.output_root.resolve() / ("coverage-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    spec = read(SPEC)
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest, relative
    snapshot = source_snapshot(ROOT, output / "source.zip")
    (output / "source.json").write_text(json.dumps(snapshot, indent=2))
    print(json.dumps({"output": str(output), "workers": 2}), flush=True)
    with ThreadPoolExecutor(max_workers=2) as executor:
        trials = list(executor.map(lambda task: child(task, output), spec["tasks"]))
    (output / "trials.json").write_text(json.dumps(trials, indent=2))
    result = audit_coverage(output)
    (output / "coverage-result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps({"status": result["status"], "output": str(output)}), flush=True)
    if not args.coverage_only:
        run_viewer(output / ("viewer-" + uuid.uuid4().hex), spec)


if __name__ == "__main__":
    main()
