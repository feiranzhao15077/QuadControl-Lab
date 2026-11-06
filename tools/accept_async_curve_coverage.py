"""Sequential frozen coverage without changing the qualified async runtime."""

import argparse
import copy
import json
import os
import traceback
import uuid
from pathlib import Path

from navigation.async_curve_mission import AsyncCurveMission
from navigation.benchmark import run_scenario
from tools.accept_curve_coverage import write
from tools.accept_curve_forward import audit_front
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import audit_physics, source_check
from tools.audit_async_curve import audit
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/async_curve_coverage_v3.json"


def validate_dependencies(spec):
    for name, digest in spec["dependencies"].items():
        assert sha(ROOT / name) == digest, name
    backend = read(ROOT / spec["backend_protocol"])
    for name, digest in backend["dependencies"].items():
        assert sha(ROOT / name) == digest, name


def case_spec(spec, task):
    effective = copy.deepcopy(read(ROOT / spec["backend_protocol"]))
    effective["protocol_id"] = spec["protocol_id"] + "-" + task["id"]
    effective["settings"]["targets_enu_m"] = copy.deepcopy(task["targets_enu_m"])
    effective["gates"]["minimum_active_splices"] = task["minimum_active_splices"]
    return effective


def make_mission(spec, task):
    effective = case_spec(spec, task)
    folder = ROOT / "configs/autonomy"
    tier = read(folder / "curve_speed_100_sparse_original_start_v1.json")
    tier["protocol_id"] = effective["protocol_id"]
    tier["base_case_id"] = task["base_case_id"]
    flight_task = {**tier["tasks"][0], "id": task["id"]}
    mission = AsyncCurveMission(
        tier,
        flight_task,
        read(folder / "phase2_truth_navigation.json"),
        read(folder / "continuous_curve_v1.json"),
        read(folder / "curve_forward_v1.json") | read(folder / "curve_braking_sight_v1.json"),
        async_settings=effective["settings"],
        role="nominal",
    )
    assert mission.protocol["measurement_noise"]["seed"] == task["noise_seed"]
    if spec.get("ground_attitude_execution") is not None:
        mission.protocol["ground_attitude_execution"] = spec["ground_attitude_execution"]
    mission.protocol["async_coverage"] = {
        "protocol_id": spec["protocol_id"],
        "task": task,
        "backend_protocol_sha256": sha(ROOT / spec["backend_protocol"]),
    }
    return mission


def audit_case(manifest, spec, task):
    effective = case_spec(spec, task)
    record = read(manifest)
    assert record["known_map_protocol"]["measurement_noise"]["seed"] == task["noise_seed"]
    assert record["known_map_protocol"]["async_coverage"]["task"] == task
    sight = read(ROOT / "configs/autonomy/curve_forward_v1.json") | read(
        ROOT / "configs/autonomy/curve_braking_sight_v1.json"
    )
    sight["front"]["camera"]["range_m"] = 6.0
    result = audit(manifest, effective, "nominal", sight)
    window = result["moving_chain"]
    duration = window["end_s"] - window["start_s"]
    assert duration >= task["minimum_chain_duration_s"], duration
    result["moving_chain"]["duration_s"] = duration
    result["minimum_clearance_m"] = record["continuous_audit"][
        "minimum_surface_clearance_lower_bound_m"
    ]
    if spec.get("ground_attitude_execution") is not None:
        assert record["ground_attitude_execution"] == spec["ground_attitude_execution"]
        ground = record["ground_attitude_report"]
        assert ground["normalized_consumer_views"] > 0
        assert not ground["raw_plant_and_integrator_states_modified"]
        assert ground["first_normalized_view"]["view_quaternion_norm_error"] <= 1e-9
        result["ground_attitude_report"] = ground
    if prefix := spec.get("repair_prefix"):
        previous = Path(prefix["manifest"])
        assert sha(previous) == prefix["manifest_sha256"]
        equal = {}
        for name in prefix["files"]:
            before = previous.with_name(name).read_bytes()
            with manifest.with_name(name).open("rb") as stream:
                equal[name] = stream.read(len(before)) == before
            assert equal[name], name
        result["failed_attempt_numeric_prefix_equal"] = equal
    return result


def run_case(output, spec, task):
    folder = output / task["id"]
    folder.mkdir()
    write(folder / "task.json", task)
    write(folder / "effective-async-protocol.json", case_spec(spec, task))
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
            (folder / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        finally:
            # Runner setup can fail before its own stream/mission cleanup begins.
            mission.navigator.close()
        (manifest,) = (folder / "flight").glob("*/manifest.json")
        result = audit_case(manifest, spec, task)
    except BaseException:
        (folder / "audit-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        result = {"status": "FAIL"}
        manifests = list((folder / "flight").glob("*/manifest.json"))
        if len(manifests) == 1:
            manifest = manifests[0]
            result.update(manifest=str(manifest), physical_status=read(manifest)["status"])
            events = list(rows(manifest.with_name("events.jsonl")))
            result["committed_active_splices"] = sum(
                e["kind"] == "curve_plan_committed" and e.get("async", False) for e in events
            )
            result["proposal_outcomes"] = [
                e for e in events if e["kind"] in {"async_rejected", "async_precondition_denied"}
            ]
            # A failed capability gate is never overwritten by a safety-only pass.
            try:
                audit_physics(manifest)
                sight = read(ROOT / "configs/autonomy/curve_forward_v1.json") | read(
                    ROOT / "configs/autonomy/curve_braking_sight_v1.json"
                )
                sight["front"]["camera"]["range_m"] = 6.0
                result["fallback_physics_and_front"] = {
                    "status": "PASS",
                    "front": audit_front(manifest, read(manifest), sight, "sight_nominal"),
                }
            except BaseException:
                (folder / "fallback-audit-error.txt").write_text(
                    traceback.format_exc(), encoding="utf-8"
                )
                result["fallback_physics_and_front"] = {"status": "FAIL"}
    write(folder / "result.json", result)
    return {"id": task["id"], **result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--spec", type=Path, default=SPEC)
    args = parser.parse_args()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        assert os.environ.get(key) == "1", key
    spec = read(args.spec)
    validate_dependencies(spec)
    output = args.output_root / ("async-coverage-" + uuid.uuid4().hex)
    output.mkdir(parents=True)
    (output / "protocol.json").write_bytes(args.spec.read_bytes())
    write(output / "source.json", source_snapshot(ROOT, output / "source.zip"))
    print(output, flush=True)
    results = []
    for task in spec["tasks"]:
        result = run_case(output, spec, task)
        results.append(result)
        print(json.dumps(result), flush=True)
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
