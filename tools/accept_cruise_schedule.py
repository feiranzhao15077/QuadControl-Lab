"""Frozen reference-speed scheduling development and separate noise validation."""

import argparse
import copy
import csv
import json
import os
import traceback
import uuid
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import DepthFrame, calibration
from core.state import rotation_from_quaternion
from navigation.benchmark import run_scenario
from navigation.cruise_schedule import MODEL, CruiseScheduleMission
from navigation.free_volume import balls_in_view
from tools.accept_continuous_curve import pva
from tools.accept_curve_coverage import write
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_async_curve import audit
from visualization.journal import source_snapshot

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/cruise_schedule_v3.json"


def moving_metrics(path, window, target):
    arc = 0.0
    previous = first = last = None
    with path.with_name("samples.csv").open(newline="") as stream:
        for row in csv.DictReader(stream):
            time_s = float(row["sim_time_s"])
            if not window["start_s"] <= time_s <= window["end_s"]:
                continue
            speed = float(np.linalg.norm([float(row[k]) for k in ("vx", "vy", "vz")]))
            point = np.array([float(row[k]) for k in ("px", "py", "pz")])
            if previous is not None:
                arc += (speed + previous[1]) * 0.5 * (time_s - previous[0])
            else:
                first = point
            previous, last = (time_s, speed), point
    duration = window["end_s"] - window["start_s"]
    direction = np.array(target) - first
    return {
        "sampled_arc_length_m": arc,
        "mean_physical_speed_mps": arc / duration,
        "net_progress_toward_final_proposal_m": float(
            (last - first) @ direction / np.linalg.norm(direction)
        ),
    }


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
    frames = {f["packet"]["sequence"]: f for f in rows(path.with_name("front-depth.jsonl"))}
    chain_peak = 0.0
    for event in triggers:
        expected_source = (
            "ESTIMATED_FORWARD_DEPTH_AND_CERTIFIED_REFERENCE"
            if event["reason"] == "PREDICTED_FORWARD_RESERVE_LOSS"
            else "CERTIFIED_REFERENCE_ONLY"
        )
        assert event["source"] == expected_source
        proof = proofs[event["prior_certificate_sha256"]]
        times = (
            np.arange(round(proof["start_s"] / 0.01) + 1, round(event["time_s"] / 0.01) + 1) * 0.01
            + 0.2
        )
        peak = max(float(np.linalg.norm(pva(proof, t)[1])) for t in times)
        chain_peak = max(chain_peak, peak)
        if spec["schedule"].get("speed_peak_scope") == "CHAIN":
            peak = chain_peak
        assert abs(peak - event["future_peak_reference_speed_mps"]) < 1e-10
        predicted = float(np.linalg.norm(pva(proof, event["future_time_s"])[1]))
        assert abs(predicted - event["future_reference_speed_mps"]) < 1e-10
        if event["active_splices_before"]:
            assert event["age_s"] >= spec["schedule"]["minimum_ownership_s"]
            if event["reason"] == "PREDICTED_REFERENCE_SPEED_LOSS":
                assert event["future_reference_speed_mps"] <= (
                    spec["schedule"]["retained_peak_speed_fraction"]
                    * event["future_peak_reference_speed_mps"]
                )
            else:
                assert event["reason"] == "PREDICTED_FORWARD_RESERVE_LOSS"
                guard = event["forward_reserve"]
                assert guard["outcome"] == "PREDICTED_FORWARD_RESERVE_LOSS"
                horizon = spec["schedule"]["visibility_guard_horizon_s"]
                assert abs(guard["time_s"] - event["time_s"] - horizon) < 1e-10
                released = [
                    e["frame_sequence"]
                    for e in events
                    if e["kind"] == "front_depth_release" and e["time_s"] <= event["time_s"]
                ]
                assert guard["frame_sequence"] == released[-1]
                frame = frames[guard["frame_sequence"]]
                packet = DepthFrame(**frame["packet"])
                age = event["time_s"] - packet.timestamp_s
                assert 0 <= age <= sight["front"]["maximum_age_s"] + 1e-10
                assert abs(guard["capture_age_s"] - age) < 1e-10
                reaction = (
                    age
                    + sight["sight"]["control_period_s"]
                    + sight["sight"]["active_planning_budget_s"]
                )
                required = (
                    proof["motion_bounds"]["speed_mps"] * reaction
                    + proof["brake_family_bounds"]["speed_mps"] * proof["stop_duration_s"]
                    + sight["sight"]["forward_reserve_m"]
                )
                pos, vel, _ = pva(proof, guard["time_s"])
                speed = np.linalg.norm(vel)
                center = pos + required * vel / speed if speed > 0 else pos
                assert abs(required - guard["required_forward_m"]) < 1e-10
                assert np.max(np.abs(center - guard["probe_center_enu_m"])) < 1e-10
                sensor = m["known_map_protocol"]["sensor"]
                radius = (
                    sight["front"]["probe_radius_m"]
                    + sensor["position_budget_m"]
                    + 2 * sensor["range_m"] * np.sin(np.deg2rad(sensor["attitude_budget_deg"]) / 2)
                )
                assert abs(radius - guard["probe_radius_m"]) < 1e-10
                q = np.array(frame["attitude_wxyz"])
                rotation = rotation_from_quaternion(q / np.linalg.norm(q))
                bounds = calibration({**sensor, **sight["front"]["camera"]})[:4]
                minimum_speed = read(ROOT / "configs/autonomy/continuous_curve_v1.json")[
                    "settings"
                ]["minimum_reference_speed_mps"]
                visible = (
                    speed >= minimum_speed
                    and guard["time_s"] + reaction < proof["start_s"] + proof["duration_s"]
                    and balls_in_view(
                        ((center - frame["position_enu_m"]) @ rotation)[None],
                        np.array([radius]),
                        packet.free_radius_m,
                        *bounds,
                    )[0]
                )
                assert not visible
    result["moving_chain"]["duration_s"] = (
        result["moving_chain"]["end_s"] - result["moving_chain"]["start_s"]
    )
    result["schedule_triggers"] = triggers
    result["ground_attitude_report"] = m["ground_attitude_report"]
    result["minimum_clearance_m"] = m["continuous_audit"]["minimum_surface_clearance_lower_bound_m"]
    result["moving_progress"] = moving_metrics(
        path, result["moving_chain"], spec["targets_enu_m"][-1]
    )
    write(path.parents[2] / "component-audit.json", {**result, "status": "COMPONENT_PASS_ONLY"})
    assert result["moving_chain"]["duration_s"] >= spec["minimum_chain_duration_s"]
    if gates := spec.get("progress_gates"):
        for key, floor in gates.items():
            assert result["moving_progress"][key] >= floor, (key, result["moving_progress"][key])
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
    if baseline := spec.get("progress_baseline"):
        assert sha(Path(baseline["manifest"])) == baseline["manifest_sha256"]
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
            if (folder / "component-audit.json").exists():
                component = read(folder / "component-audit.json")
                result["moving_chain"] = component["moving_chain"]
                result["moving_progress"] = component["moving_progress"]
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
