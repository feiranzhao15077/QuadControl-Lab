"""Frozen reference-speed scheduling development and separate noise validation."""

import argparse
import copy
import json
import os
import traceback
import uuid
from pathlib import Path

import numpy as np

from navigation.benchmark import run_scenario
from navigation.cruise_schedule import MODEL, CruiseScheduleMission
from tools.accept_continuous_curve import pva
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_async_curve import audit
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/cruise_schedule_v1.json"


def effective(spec, task):
    backend = copy.deepcopy(read(ROOT / spec["backend_protocol"]))
    backend["protocol_id"] = spec["protocol_id"] + "-" + task["id"]
    backend["settings"]["targets_enu_m"] = copy.deepcopy(spec["targets_enu_m"])
    backend["gates"]["minimum_active_splices"] = 4
    return backend


def make_mission(spec, task):
    folder = ROOT / "configs/autonomy"
    backend = effective(spec, task)
    tier = read(folder / "curve_speed_100_sparse_original_start_v1.json")
    tier.update(protocol_id=backend["protocol_id"], base_case_id=task["base_case_id"])
    mission = CruiseScheduleMission(
        tier,
        {**tier["tasks"][0], "id": task["id"]},
        read(folder / "phase2_truth_navigation.json"),
        read(folder / "continuous_curve_v1.json"),
        read(folder / "curve_forward_v1.json") | read(folder / "curve_braking_sight_v1.json"),
        async_settings=backend["settings"],
        role="nominal",
        schedule=spec["schedule"],
    )
    mission.protocol["ground_attitude_execution"] = spec["ground_attitude_execution"]
    mission.protocol["cruise_schedule_task"] = task
    assert mission.protocol["measurement_noise"]["seed"] == task["noise_seed"]
    return mission


def audit_case(path, spec, task):
    m = read(path)
    assert m["known_map_protocol"]["cruise_schedule"] == {
        "model": MODEL,
        "settings": spec["schedule"],
    }
    assert m["known_map_protocol"]["cruise_schedule_task"] == task
    assert m["known_map_protocol"]["measurement_noise"]["seed"] == task["noise_seed"]
    assert m["ground_attitude_execution"] == spec["ground_attitude_execution"]
    sight = read(ROOT / "configs/autonomy/curve_forward_v1.json") | read(
        ROOT / "configs/autonomy/curve_braking_sight_v1.json"
    )
    sight["front"]["camera"]["range_m"] = 6.0
    result = audit(path, effective(spec, task), "nominal", sight)
    events = list(rows(path.with_name("events.jsonl")))
    triggers = [e for e in events if e["kind"] == "cruise_schedule_trigger"]
    proofs = {
        e["proof"]["certificate_sha256"]: e["proof"]
        for e in events
        if e["kind"] == "curve_plan_committed"
    }
    assert len(triggers) == 4
    for event in triggers:
        assert event["source"] == "CERTIFIED_REFERENCE_ONLY"
        proof = proofs[event["prior_certificate_sha256"]]
        times = (
            np.arange(round(proof["start_s"] / 0.01) + 1, round(event["time_s"] / 0.01) + 1) * 0.01
            + 0.2
        )
        peak = max(float(np.linalg.norm(pva(proof, t)[1])) for t in times)
        assert abs(peak - event["future_peak_reference_speed_mps"]) < 1e-10
        predicted = float(np.linalg.norm(pva(proof, event["future_time_s"])[1]))
        assert abs(predicted - event["future_reference_speed_mps"]) < 1e-10
        if event["active_splices_before"]:
            assert event["age_s"] >= spec["schedule"]["minimum_ownership_s"]
            assert event["future_reference_speed_mps"] <= (
                spec["schedule"]["retained_peak_speed_fraction"]
                * event["future_peak_reference_speed_mps"]
            )
    result["moving_chain"]["duration_s"] = (
        result["moving_chain"]["end_s"] - result["moving_chain"]["start_s"]
    )
    result["schedule_triggers"] = triggers
    result["ground_attitude_report"] = m["ground_attitude_report"]
    result["minimum_clearance_m"] = m["continuous_audit"]["minimum_surface_clearance_lower_bound_m"]
    assert result["moving_chain"]["duration_s"] >= spec["minimum_chain_duration_s"]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    args = parser.parse_args()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        assert os.environ.get(key) == "1", key
    spec = read(SPEC)
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    backend = read(ROOT / spec["backend_protocol"])
    for name, digest in backend["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    output = args.output_root / ("cruise-schedule-" + uuid.uuid4().hex)
    output.mkdir()
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(output, flush=True)
    results = []
    for task in spec["tasks"]:
        folder = output / task["id"]
        folder.mkdir()
        write(folder / "task.json", task)
        try:
            mission = make_mission(spec, task)
            try:
                run_scenario(
                    mission.case["id"],
                    estimated=True,
                    mission=mission,
                    output_root=folder / "flight",
                    measurement_noise=mission.protocol["measurement_noise"],
                )
            except BaseException:
                (folder / "flight-exception.txt").write_text(
                    traceback.format_exc(), encoding="utf-8"
                )
            finally:
                mission.navigator.close()
            (path,) = (folder / "flight").glob("*/manifest.json")
            result = audit_case(path, spec, task)
        except BaseException:
            (folder / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
            result = {"status": "FAIL"}
            paths = list((folder / "flight").glob("*/manifest.json"))
            if len(paths) == 1:
                result.update(manifest=str(paths[0]), physical_status=read(paths[0])["status"])
                result["outcomes"] = [
                    e
                    for e in rows(paths[0].with_name("events.jsonl"))
                    if e["kind"] in {"async_rejected", "async_precondition_denied"}
                ]
        write(folder / "result.json", result)
        results.append({"id": task["id"], **result})
        print(json.dumps(results[-1]), flush=True)
        if result["status"] != "PASS":
            break
    source_check(output)
    unrun = [t["id"] for t in spec["tasks"][len(results) :]]
    verdict = {
        "status": "PASS" if not unrun and all(r["status"] == "PASS" for r in results) else "FAIL",
        "results": results,
        "unrun": unrun,
    }
    write(output / "result.json", verdict)
    print(verdict["status"], flush=True)
    if verdict["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
