"""Run and independently audit the four predeclared M1 formal-plant flights."""

import argparse
import json
import time
import traceback
import uuid
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

from navigation.benchmark import run_scenario
from navigation.curve_coverage import ROOT, SPEC, CurveCoverageMission, task_configuration
from navigation.screened_clearance import MODEL as CLEARANCE_MODEL
from tools.accept_curve_flight import LIMITS, replay
from tools.accept_rolling import read, replay_rolling, rows, sha
from tools.accept_rolling_coverage import audit_physics, source_check
from visualization.journal import source_snapshot


def write(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def baseline_manifest(spec):
    baseline = spec["collinear_baseline"]
    path = Path(baseline["manifest"])
    assert sha(path) == baseline["manifest_sha256"], "Historical collinear manifest changed"
    assert sha(path.with_name("samples.csv")) == baseline["samples_sha256"]
    manifest = read(path)
    assert manifest["status"] == "COMPLETED"
    assert manifest["state_sha256"] == baseline["state_sha256"]
    return path, manifest


def audit_reference(path, task, spec, manifest):
    navigation = manifest["observed_navigation"]
    rolling = navigation["rolling"]
    settings = manifest["known_map_protocol"]["navigation"]
    budget, curves, straight = 0., 0, 0
    denials, denied_attempts = [], []
    for event in rows(path.with_name("events.jsonl")):
        kind = event["kind"]
        if kind == "certified_local_plan":
            budget += float(np.linalg.norm(
                np.array(event["target_enu_m"]) - event["start_enu_m"]))
        elif kind == "rolling_plan_committed":
            straight += 1
            charge = float(np.linalg.norm(
                np.array(event["target_enu_m"]) - event["bypassed_stop_enu_m"]))
            assert abs(charge - event["added_reference_length_m"]) <= 1e-12
            budget += charge
        elif kind == "curve_plan_committed":
            curves += 1
            proof = event["proof"]
            assert proof["start_s"] == event["time_s"]
            assert proof["stop_duration_s"] == manifest["mission_protocol"]["mission"]["stop_duration_s"]
            controls = np.array(proof["controls_enu_m"])
            incoming = controls[1] - controls[0]
            outgoing = controls[-1] - event["bypassed_stop_enu_m"]
            assert np.linalg.norm(np.cross(incoming, outgoing)) > 1e-10
            budget += float(np.linalg.norm(np.diff(controls, axis=0), axis=1).sum())
            assert abs(budget - event["cumulative_reference_budget_m"]) <= 1e-10
        elif kind == "curve_admission_denied":
            assert event["source"] == "ESTIMATED" and event["admitted"] is False
            proof = event["proof"]
            assert proof["accepted"] and proof["start_s"] == event["time_s"]
            denials.append({"time_s": event["time_s"],
                            "certificate_sha256": proof["certificate_sha256"]})
        elif kind == "rolling_attempt" and event["reason"] == "CURVE_ADMISSION_DENIED_KEEP_PRIOR_STOP":
            assert event["accepted"] is False and event["source"] == "ESTIMATED"
            denied_attempts.append(event["time_s"])
        assert budget <= settings["maximum_executed_path_m"] + 1e-10
    assert abs(budget - navigation["executed_reference_length_m"]) <= 1e-10
    assert (curves, straight, curves + straight) == (
        rolling["curve_commits"], rolling["straight_commits"], rolling["commits"])
    assert curves >= task["minimum_curve_commits"], "Required moving curve coverage missing"
    if task["deny_curves"]:
        assert curves == 0 and len(denials) >= 1
        assert denied_attempts == [denial["time_s"] for denial in denials]
        _, baseline = baseline_manifest(spec)
        assert straight == baseline["observed_navigation"]["rolling"]["commits"] > 0
        for key in ("state_sha256", "sample_count", "mission_physical_final", "final_state",
                    "metrics", "continuous_audit", "estimation_metrics", "disarmed_at_s",
                    "covariance_minimum_eigenvalue"):
            assert manifest[key] == baseline[key], f"Collinear baseline differs at {key}"
        assert sha(path.with_name("samples.csv")) == spec["collinear_baseline"]["samples_sha256"]
        proof = replay_rolling(path, LIMITS)
    else:
        assert not denials and not denied_attempts
        proof = replay(path)
    return {"charged_reference_m": budget, "curve_denials": denials, "reference_replay": proof,
            "collinear_baseline_identical": task["deny_curves"]}


def audit_trial(path, task, spec):
    manifest = read(path)
    expected, _ = task_configuration(spec, task)
    assert manifest["known_map_protocol"] == {**expected, "clearance_audit_execution": CLEARANCE_MODEL}
    assert manifest["dt_physics_s"] == .001
    navigation = manifest["observed_navigation"]
    assert navigation["localization_source"] == "ESTIMATED"
    assert navigation["truth_geometry_input"] == "ABSENT_FROM_NAVIGATOR_INTERFACE"
    assert navigation["maximum_planning_wall_s"] <= expected["gates"]["maximum_planning_wall_s"]
    assert manifest["mission_physical_final"]["time_s"] <= expected["navigation"]["maximum_duration_s"]
    for key, limit in LIMITS.items():
        assert manifest["metrics"]["reference_" + key] <= limit + 1e-10
    physics = audit_physics(path)
    reference = audit_reference(path, task, spec, manifest)
    return {"status": "PASS", "manifest_sha256": sha(path),
            "state_sha256": manifest["state_sha256"], "samples": manifest["sample_count"],
            "physical_final": manifest["mission_physical_final"], "metrics": manifest["metrics"],
            "continuous_audit": manifest["continuous_audit"],
            "rolling": navigation["rolling"], "physical_audits": physics, **reference}


def run_trial(task, spec, folder):
    folder.mkdir()
    trial = {"id": task["id"], "status": "FAIL", "manifest": None}
    started = time.perf_counter()
    try:
        mission = CurveCoverageMission(spec, task)
        run_scenario(mission.case["id"], estimated=True, mission=mission,
                     output_root=folder / "flight",
                     measurement_noise=mission.protocol["measurement_noise"])
    except Exception:
        (folder / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    paths = list((folder / "flight").glob("*/manifest.json"))
    if len(paths) == 1:
        trial.update(manifest=str(paths[0]), physical_status=read(paths[0])["status"])
    trial["wall_s"] = time.perf_counter() - started
    write(folder / "trial.json", trial)
    return trial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    spec = read(SPEC)
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest, f"Frozen dependency changed: {relative}"
    baseline_manifest(spec)

    output = args.output_root.resolve() / ("curve-coverage-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    source = source_snapshot(ROOT, output / "source.zip")
    write(output / "source.json", source)
    print(json.dumps({"output": str(output)}), flush=True)
    trials = {}
    with ProcessPoolExecutor(max_workers=spec["workers"]) as pool:
        futures = {pool.submit(run_trial, task, spec, output / task["id"]): task
                   for task in spec["tasks"]}
        for future in as_completed(futures):
            task = futures[future]
            trial = future.result()
            trials[task["id"]] = trial
            print(json.dumps(trial), flush=True)
    source_check(output)
    for task in spec["tasks"]:
        trial = trials[task["id"]]
        folder = output / task["id"]
        try:
            assert trial["physical_status"] == "COMPLETED", "Formal flight did not complete"
            trial.update(audit_trial(Path(trial["manifest"]), task, spec))
        except Exception:
            (folder / "audit-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        write(folder / "result.json", trial)
        print(json.dumps({"id": task["id"], "audit": trial["status"]}), flush=True)
    passed = all(trial["status"] == "PASS" for trial in trials.values())
    result = {"status": "CURVE_COVERAGE_PASS" if passed else "CURVE_COVERAGE_FAIL",
              "output": str(output), "protocol_sha256": sha(output / "protocol.json"),
              "source_zip_sha256": sha(output / "source.zip"),
              "results": [trials[task["id"]] for task in spec["tasks"]]}
    write(output / "result.json", result)
    print(json.dumps({"status": result["status"], "output": str(output)}), flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
