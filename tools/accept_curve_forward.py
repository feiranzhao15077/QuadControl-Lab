"""M4 second round: exact compact RK4 state and independent front-depth admission."""

import argparse
import csv
import json
import math
import time
import traceback
import uuid
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import DepthFrame, calibration
from core.state import QuadState, rotation_from_quaternion
from navigation.benchmark import run_scenario
from navigation.continuous_curve import ROOT, SPEC as CURVE_SPEC, ContinuousCurveMission
from navigation.forward_curve import SOURCE, ForwardCurveMission
from navigation.free_volume import balls_in_view
from tools.accept_continuous_curve import audit_handoffs, pva
from tools.accept_curve_coverage import write
from tools.accept_curve_flight import replay
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import audit_physics, source_check
from visualization.journal import source_snapshot

SPEC = ROOT / "configs/autonomy/curve_forward_v1.json"
EXECUTION = "COMPACT_STAGE_STATE_V2"


def frozen(entry):
    path = Path(entry["manifest"])
    assert sha(path) == entry["manifest_sha256"]
    m = read(path)
    assert m["status"] == "COMPLETED" and m["state_sha256"] == entry["state_sha256"]
    assert sha(path.with_name("samples.csv")) == entry["samples_sha256"]
    return path, m


def paired_state_timing(path, spec):
    with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
        vectors = [np.array([float(r[k]) for k in (
            "px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz")])
            for i, r in enumerate(csv.DictReader(stream)) if i % spec["state_timing_stride"] == 0]
    for vector in vectors:
        assert QuadState.from_vector(vector).as_vector().tobytes() == (
            QuadState.from_vector_compact(vector).as_vector().tobytes())
    timings = {"ordinary": [], "compact": []}
    functions = {"ordinary": QuadState.from_vector, "compact": QuadState.from_vector_compact}
    for order in (("ordinary", "compact"), ("compact", "ordinary")) * 2:
        for mode in order:
            call = functions[mode]
            start = time.perf_counter_ns()
            for _ in range(16):
                for vector in vectors:
                    call(vector)
            timings[mode].append((time.perf_counter_ns() - start) / (len(vectors) * 16 * 1000))
    return {"recorded_vectors": len(vectors), "calls_per_measurement": len(vectors)*16,
            "microseconds_per_call": timings,
            "median_speedup": float(np.median(timings["ordinary"])/np.median(timings["compact"]))}


def audit_front(path, manifest, spec, role):
    record = manifest["known_map_protocol"]["forward_experiment"]
    options = spec["front"]
    expected_delay = spec["roles"][role]["transport_delay_s"]
    radius_cap = spec["roles"][role].get("free_radius_cap_m")
    sight = spec.get("sight")
    assert record == {"protocol_id": spec["protocol_id"], "role": role,
                      "transport_delay_s": expected_delay, "settings": options, "sensor_source": SOURCE}
    settings = {**manifest["known_map_protocol"]["sensor"], **options["camera"]}
    bounds = calibration(settings)[:4]
    snapshots = list(rows(path.with_name("front-depth.jsonl")))
    indices = {x["packet"]["sample_index"] for x in snapshots}
    accepted = {e["sample_index"]: e for e in rows(path.with_name("estimation.jsonl"))
                if e["sample_index"] in indices}
    frames, rotations = {}, {}
    rng = np.random.default_rng(options["noise_seed"])
    error = options["range_error_bound_m"]
    dt = manifest["dt_physics_s"]
    control_period = manifest["protocol"]["dt_inner_s"]
    for i, item in enumerate(snapshots):
        frame = DepthFrame(**item["packet"])
        pose = accepted[frame.sample_index]
        assert frame.sequence == i and frame.view_index == 0 and frame.scan_roll_rad == 0
        assert frame.source == SOURCE and item["source"] == pose["source"] == "ESTIMATED"
        assert abs(frame.timestamp_s - frame.sample_index * dt) <= 1e-12
        assert pose["time_s"] == item["pose_time_s"] == frame.timestamp_s
        assert frame.sample_index % round(options["period_s"] / dt) == 0
        assert pose["estimate_state"][:3] == item["position_enu_m"]
        assert pose["estimate_state"][6:10] == item["attitude_wxyz"]
        assert abs(item["scheduled_release_s"] - frame.timestamp_s - expected_delay) <= 1e-12
        ideal_ranges = np.array(item["ideal_ranges_audit_only_m"])
        ideal_free = np.array(item["ideal_free_radius_audit_only_m"])
        assert np.all(ideal_free <= ideal_ranges + 1e-9)
        simulated_error = rng.uniform(-error, error, len(ideal_ranges)) * frame.hit_mask
        measured = np.clip(ideal_ranges + simulated_error, 0., settings["range_m"])
        assert np.array_equal(frame.ranges_m, measured)
        expected_free = np.maximum(0., np.minimum(measured, ideal_free)-error)
        if radius_cap is not None:
            expected_free = np.minimum(expected_free, radius_cap)
        assert np.array_equal(frame.free_radius_m, expected_free)
        frames[i] = frame
        rotations[i] = rotation_from_quaternion(np.array(item["attitude_wxyz"]))
    latest, prior, release_index = None, None, -1
    outcome_counts, gate_by_time = Counter(), {}
    release_delays, gate_ages, active_commits = [], [], []
    radius = (options["probe_radius_m"] + settings["position_budget_m"]
              + 2 * settings["range_m"] * np.sin(np.deg2rad(settings["attitude_budget_deg"]) / 2))
    for event in rows(path.with_name("events.jsonl")):
        kind, t = event["kind"], event["time_s"]
        if kind == "front_depth_release":
            i = event["frame_sequence"]
            assert i == release_index + 1
            release_index, latest = i, frames[i]
            expected = snapshots[i]["scheduled_release_s"]
            assert event["source"] == "ESTIMATED" and event["capture_s"] == latest.timestamp_s
            assert event["scheduled_release_s"] == expected
            assert abs(t - math.ceil((expected-1e-10)/control_period)*control_period) <= 1e-10
            release_delays.append(t - latest.timestamp_s)
        elif kind == "curve_plan_committed":
            if "prior_certificate_sha256" in event:
                assert gate_by_time[t] == "MEASURED_FORWARD_PROBE"
                if sight is not None:
                    assert event["planning_wall_s"] <= sight["active_planning_budget_s"]
                active_commits.append(t)
            prior = event["proof"]
        elif kind in {"rolling_plan_committed", "certified_local_plan"}:
            prior = None
        elif kind == "front_depth_gate":
            assert event["source"] == "ESTIMATED" and prior is not None
            assert event["prior_certificate_sha256"] == prior["certificate_sha256"]
            assert prior["start_s"] < t < prior["start_s"] + prior["duration_s"]
            position, velocity, _ = pva(prior, t)
            speed = np.linalg.norm(velocity)
            point = position
            enough_time = True
            moving = speed >= spec["curve_settings"]["minimum_reference_speed_mps"]
            if sight is None and speed > 0:
                point = position + options["lookahead_m"]*velocity/speed
            if sight is not None:
                brake = prior["brake_family_bounds"]["speed_mps"] * prior["stop_duration_s"]
                assert abs(event["brake_bound_m"] - brake) <= 1e-12
            assert abs(radius - event["probe_radius_with_pose_margin_m"]) <= 1e-12
            outcome = "MISSING"
            if latest is not None:
                i = latest.sequence
                age = t - latest.timestamp_s
                assert event["frame_sequence"] == i and abs(event["capture_age_s"]-age) <= 1e-12
                gate_ages.append(age)
                outcome = "STALE"
                if 0 <= age <= options["maximum_age_s"] + 1e-10:
                    if sight is not None:
                        reaction = age + control_period + sight["active_planning_budget_s"]
                        travel = reaction * prior["motion_bounds"]["speed_mps"]
                        required = travel + brake + sight["forward_reserve_m"]
                        assert abs(event["reaction_s"] - reaction) <= 1e-12
                        assert abs(event["reaction_bound_m"] - travel) <= 1e-12
                        assert abs(event["required_forward_m"] - required) <= 1e-12
                        if moving:
                            point = position + required*velocity/speed
                        enough_time = t + reaction < prior["start_s"] + prior["duration_s"]
                    local = (point - snapshots[i]["position_enu_m"]) @ rotations[i]
                    clear = moving and enough_time and balls_in_view(
                        local[None, :], np.array([radius]), latest.free_radius_m, *bounds,
                    )[0]
                    outcome = "MEASURED_FORWARD_PROBE" if clear else "UNOBSERVED_PROBE"
            else:
                assert event["frame_sequence"] is None and event["capture_age_s"] is None
            assert np.max(np.abs(point - event["probe_center_enu_m"])) <= 1e-10
            assert event["outcome"] == outcome
            outcome_counts[outcome] += 1
            gate_by_time[t] = outcome
        elif kind == "rolling_attempt" and t in gate_by_time:
            if gate_by_time[t] != "MEASURED_FORWARD_PROBE":
                assert not event["accepted"] and event["reason"] == "FRONT_DEPTH_KEEP_PRIOR_CERTIFIED_CURVE"
    assert release_index + 1 == len(frames)
    return {"captured_frames": len(frames), "released_frames": len(release_delays),
            "release_delay_sim_s": [min(release_delays), max(release_delays)],
            "gate_age_sim_s": [min(gate_ages), max(gate_ages)], "outcomes": dict(outcome_counts),
            "front_supported_active_commit_times_s": active_commits}


def run_trial(spec, role, output):
    folder = output / role
    folder.mkdir()
    curve_spec = read(CURVE_SPEC)
    try:
        mission = (ContinuousCurveMission(curve_spec, "nominal") if role == "compact_exact"
                   else ForwardCurveMission(curve_spec, spec, role))
        mission.protocol["plant_execution"] = EXECUTION
        started = time.perf_counter()
        run_scenario(mission.case["id"], estimated=True, mission=mission, output_root=folder,
                     measurement_noise=mission.protocol["measurement_noise"])
        elapsed = time.perf_counter() - started
    except Exception:
        (folder / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        elapsed = None
    path = next(folder.glob("*/manifest.json"), None)
    verdict = {"role": role, "manifest": str(path) if path else None, "wall_s": elapsed,
               "physical_status": read(path)["status"] if path else None}
    write(folder / "trial.json", verdict)
    return verdict


def audit_trial(trial, spec, references):
    role = trial["role"]
    path = Path(trial["manifest"])
    m = read(path)
    assert m["status"] == "COMPLETED" and m["dt_physics_s"] == .001
    assert m["known_map_protocol"]["plant_execution"] == EXECUTION
    assert m["observed_navigation"]["truth_geometry_input"] == "ABSENT_FROM_NAVIGATOR_INTERFACE"
    physical = audit_physics(path)
    curves = replay(path)
    handoffs = audit_handoffs(path, {"settings": spec["curve_settings"]}, m)
    handoffs.pop("latest_replacement")
    front = None if role == "compact_exact" else audit_front(path, m, spec, role)
    if role == "front_nominal":
        assert front["front_supported_active_commit_times_s"]
        assert front["outcomes"].get("UNOBSERVED_PROBE", 0) > 0
        assert len(front["front_supported_active_commit_times_s"]) == m["observed_navigation"][
            "rolling"]["active_curve_splices"]
    else:
        comparison, original = references["prepared" if role == "compact_exact" else "m2"]
        for key in ("state_sha256", "sample_count", "final_state", "mission_physical_final",
                    "metrics", "continuous_audit", "estimation_metrics"):
            assert m[key] == original[key], f"{role} differs from frozen baseline at {key}"
        equivalent = spec["equivalent_files"] if role == "compact_exact" else ["samples.csv"]
        for filename in equivalent:
            assert sha(path.with_name(filename)) == sha(comparison.with_name(filename)), filename
        if role == "front_delayed":
            assert front["outcomes"].get("STALE", 0) >= 1
            assert not front["front_supported_active_commit_times_s"]
            assert m["observed_navigation"]["rolling"]["active_curve_splices"] == 0
    sim_time = m["mission_physical_final"]["time_s"]
    return {**trial, "status": "PASS", "manifest_sha256": sha(path), "state_sha256": m["state_sha256"],
            "samples": m["sample_count"], "sim_time_s": sim_time, "elapsed_runner_wall_s": m["elapsed_wall_s"],
            "headless_rtf": sim_time/m["elapsed_wall_s"], "front": front,
            "rolling": m["observed_navigation"]["rolling"], "physical_audits": physical,
            "curve_proofs": curves, "handoffs": handoffs, "metrics": m["metrics"],
            "continuous_audit": m["continuous_audit"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    parser.add_argument("--retry-front-from", type=Path,
                        help="Retain a previous passing compact trial and retry only failed front trials")
    args = parser.parse_args()
    spec = read(SPEC)
    assert read(CURVE_SPEC)["settings"] == spec["curve_settings"]
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest, f"Frozen dependency changed: {relative}"
    references = {name: frozen(item) for name, item in spec["baselines"].items()}
    retained = []
    prior_run = None
    if args.retry_front_from:
        prior_path = args.retry_front_from.resolve() / "result.json"
        prior = read(prior_path)
        assert prior["protocol_sha256"] == sha(SPEC)
        previous = {r["role"]: r for r in prior["results"]}
        retained = [previous["compact_exact"]]
        assert retained[0]["status"] == "PASS"
        assert all(previous[role]["status"] == "FAIL" for role in spec["roles"]
                   if role != "compact_exact")
        assert sha(Path(retained[0]["manifest"])) == retained[0]["manifest_sha256"]
        prior_run = {"result": str(prior_path), "sha256": sha(prior_path)}
    output = args.output_root.resolve() / ("curve-forward-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    source = source_snapshot(ROOT, output / "source.zip")
    write(output / "source.json", source)
    print(json.dumps({"output": str(output)}), flush=True)
    comparison = (prior["state_timing"] if retained
                  else paired_state_timing(references["prepared"][0], spec))
    write(output / "state-timing.json", comparison)
    trials = {}
    for role in spec["roles"]:
        if role == "compact_exact" and not retained:
            trials[role] = run_trial(spec, role, output)
            print(json.dumps(trials[role]), flush=True)
    with ProcessPoolExecutor(max_workers=2) as pool:
        futures = [pool.submit(run_trial, spec, role, output) for role in spec["roles"]
                   if role != "compact_exact"]
        for future in as_completed(futures):
            trial = future.result()
            trials[trial["role"]] = trial
            print(json.dumps(trial), flush=True)
    source_check(output)
    results = retained
    for role, trial in trials.items():
        try:
            result = audit_trial(trial, spec, references)
        except Exception:
            (output / role / "audit-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
            result = {**trial, "status": "FAIL"}
        write(output / role / "result.json", result)
        results.append(result)
        print(json.dumps({"role": role, "status": result["status"]}), flush=True)
    passed = all(r["status"] == "PASS" for r in results)
    write(output / "result.json", {
        "status": "M4_COMPACT_AND_FORWARD_PASS" if passed else "M4_COMPACT_OR_FORWARD_FAIL",
        "output": str(output), "source_commit": source["base_commit"],
        "source_zip_sha256": sha(output / "source.zip"), "protocol_sha256": sha(output / "protocol.json"),
        "state_timing": comparison, "results": results, "previous_attempt": prior_run,
    })
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
