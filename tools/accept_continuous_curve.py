"""Execute and audit the declared active-curve, fallback and replaced-family fault flights."""

import argparse
import csv
import json
import math
import time
import traceback
import uuid
from concurrent.futures import ProcessPoolExecutor, as_completed
from itertools import pairwise
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial

from navigation.benchmark import run_scenario
from navigation.continuous_curve import ROOT, SPEC, ContinuousCurveMission
from tools.accept_curve_coverage import write
from tools.accept_curve_flight import audit_one
from tools.accept_rolling import read, rows, sha
from tools.accept_rolling_coverage import source_check
from tools.audit_curve_certificate import power_matrix, restrict_matrix
from visualization.journal import source_snapshot


def baseline(spec):
    entry = spec["fallback_baseline"]
    path = Path(entry["manifest"])
    assert sha(path) == entry["manifest_sha256"]
    assert sha(path.with_name("samples.csv")) == entry["samples_sha256"]
    m = read(path)
    assert m["status"] == "COMPLETED" and m["state_sha256"] == entry["state_sha256"]
    return m


def length(points):
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def pva(proof, t):
    coeff = power_matrix(5) @ np.array(proof["controls_enu_m"])
    duration = proof["duration_s"]
    u = (t - proof["start_s"]) / duration
    polys = [Polynomial(coeff[:, axis]) for axis in range(3)]
    return np.array([[p.deriv(order)(u) / duration**order for p in polys]
                     for order in range(3)])


def minimum_reference_speed(proof, end):
    duration = proof["duration_s"]
    coeff = power_matrix(5) @ np.array(proof["controls_enu_m"])
    speed_sq = sum((Polynomial(axis).deriv() / duration) ** 2 for axis in coeff.T)
    last = (end - proof["start_s"]) / duration
    roots = [r.real for r in map(complex, speed_sq.deriv().roots())
             if abs(r.imag) < 1e-9 and 0 < r.real < last]
    return math.sqrt(max(0., min(float(speed_sq(u)) for u in (0., last, *roots))))


def audit_handoffs(path, spec, manifest):
    p = manifest["known_map_protocol"]
    options = spec["settings"]
    events = list(rows(path.with_name("events.jsonl")))
    checked = [e for e in events if e["kind"] == "active_curve_decision"
               or (e["kind"] == "curve_plan_committed" and "prior_certificate_sha256" in e)]
    indices = {round(e["time_s"] * 1000) for e in checked}
    accepted = {e["sample_index"]: e for e in rows(path.with_name("estimation.jsonl"))
                if e["sample_index"] in indices}
    budget, prior, last_depth, revision = 0., None, None, None
    chains, denials, timed_out, outcomes = [], [], [], {}
    latest_replacement = None
    for event in events:
        kind = event["kind"]
        t = event["time_s"]
        if kind == "depth_map_update":
            last_depth, revision = t, event["map_revision"]
        elif kind == "certified_local_plan":
            budget += float(np.linalg.norm(
                np.array(event["target_enu_m"]) - event["start_enu_m"]))
            prior = None
        elif kind == "rolling_plan_committed":
            budget += float(np.linalg.norm(
                np.array(event["target_enu_m"]) - event["bypassed_stop_enu_m"]))
            prior = None
        elif kind == "curve_plan_committed" or kind == "active_curve_decision":
            active = "prior_certificate_sha256" in event
            if active:
                assert prior is not None
                assert event["prior_certificate_sha256"] == prior["certificate_sha256"]
                assert event["prior_map_revision"] == prior["map_revision"] <= revision
                assert event["map_revision"] == revision
                assert event["latest_depth_time_s"] == last_depth
                assert event["prior_start_s"] == prior["start_s"] < t < event["prior_end_s"]
                assert event["prior_end_s"] == prior["start_s"] + prior["duration_s"]
                assert abs(budget - event["budget_before_m"]) <= 1e-10
                state = accepted[round(t * 1000)]
                assert state["source"] == event["source"] == "ESTIMATED"
                assert abs(state["time_s"] - t) <= 1e-10
                before = pva(prior, t)
                estimate = np.array(state["estimate_state"])
                pos_error = float(np.linalg.norm(estimate[:3] - before[0]))
                vel_error = float(np.linalg.norm(estimate[3:6] - before[1]))
                speed = float(np.linalg.norm(before[1]))
                for name, calculated in (("position_error_m", pos_error),
                                         ("velocity_error_mps", vel_error),
                                         ("reference_speed_mps", speed)):
                    assert abs(event[name] - calculated) <= 1e-10
            if kind == "active_curve_decision":
                assert event["retained_certificate_sha256"] == prior["certificate_sha256"]
                assert abs(budget - event["budget_after_m"]) <= 1e-10
                reason = event["outcome"]
                outcomes[reason] = outcomes.get(reason, 0) + 1
                if event.get("injected_timeout"):
                    assert event["proof"]["reason"] == "TIME_BUDGET"
                    assert not event["proof"]["accepted"]
                    timed_out.append(t)
                if reason == "ACTIVE_CURVE_ADMISSION_DENIED_KEEP_PRIOR":
                    assert event["proof"]["accepted"] and event["proof"]["map_revision"] == revision
                    denials.append(t)
                continue
            proof = event["proof"]
            assert proof["map_revision"] == revision and proof["start_s"] == t
            assert proof["stop_duration_s"] == p["mission"]["stop_duration_s"]
            charge = length(proof["controls_enu_m"])
            assert abs(charge - event["charged_control_polygon_m"]) <= 1e-10
            if active:
                assert 0 <= t - last_depth <= p["sensor"]["maximum_age_s"] + 1e-10
                assert event["prior_end_s"] - t >= options["minimum_remaining_s"] - 1e-10
                assert pos_error <= p["navigation"]["settled_error_m"] + 1e-10
                assert vel_error <= options["maximum_velocity_error_mps"] + 1e-10
                assert speed >= options["minimum_reference_speed_mps"] - 1e-10
                assert event["planning_wall_s"] <= p["planner"]["timeout_s"]
                delta = np.array(proof["controls_enu_m"][-1]) - before[0]
                assert np.linalg.norm(delta) <= options["maximum_lookahead_m"] + 1e-10
                assert delta @ before[1] > 0
                assert np.max(np.abs(pva(proof, t) - before)) <= 1e-10
                old_controls = np.array(prior["controls_enu_m"])
                u = (t - prior["start_s"]) / prior["duration_s"]
                old_charge = length(old_controls)
                prefix = length(restrict_matrix(5, 0, u) @ old_controls)
                assert abs(old_charge - event["replaced_full_curve_charge_m"]) <= 1e-10
                assert abs(prefix - event["executed_prefix_charge_m"]) <= 1e-10
                budget += prefix - old_charge
                chains[-1].append({
                    "time_s": t, "prior_sha256": prior["certificate_sha256"],
                    "new_sha256": proof["certificate_sha256"], "prior_map_revision": prior["map_revision"],
                    "map_revision": revision, "source": event["source"],
                    "minimum_prefix_reference_speed_mps": minimum_reference_speed(prior, t),
                    "join_speed_mps": speed, "join_velocity_enu_mps": before[1].tolist(),
                    "origin_velocity_enu_mps": pva(prior, prior["start_s"])[1].tolist(),
                    "prior_start_s": prior["start_s"],
                    "planning_wall_s": event["planning_wall_s"],
                })
                latest_replacement = proof
            else:
                chains.append([])
            budget += charge
            assert abs(budget - event["cumulative_reference_budget_m"]) <= 1e-10
            prior = proof
        assert budget <= p["navigation"]["maximum_executed_path_m"] + 1e-10
    assert abs(budget - manifest["observed_navigation"]["executed_reference_length_m"]) <= 1e-10
    rolling = manifest["observed_navigation"]["rolling"]
    assert rolling["active_curve_splices"] == sum(map(len, chains))
    longest = max(chains, key=len, default=[])
    assert rolling["maximum_consecutive_active_splices"] == len(longest)
    window = None
    if longest:
        start, end = longest[0]["prior_start_s"], longest[-1]["time_s"]
        origin = np.array(longest[0]["origin_velocity_enu_mps"])
        angles = []
        for join in longest:
            velocity = np.array(join["join_velocity_enu_mps"])
            cosine = (origin @ velocity) / (np.linalg.norm(origin) * np.linalg.norm(velocity))
            angles.append(math.degrees(math.acos(np.clip(cosine, -1., 1.))))
        with path.with_name("samples.csv").open(newline="", encoding="utf-8") as stream:
            speeds = [math.sqrt(sum(float(row[k]) ** 2 for k in ("vx", "vy", "vz")))
                      for row in csv.DictReader(stream) if start <= float(row["sim_time_s"]) <= end]
        window = {"start_s": start, "end_s": end, "maximum_heading_change_deg": max(angles),
                  "minimum_reference_speed_mps": min(j["minimum_prefix_reference_speed_mps"]
                                                     for j in longest),
                  "minimum_physical_speed_mps": min(speeds), "physical_samples": len(speeds)}
    return {"charged_reference_m": budget, "longest_chain": longest, "chain_window": window,
            "active_rejection_counts": outcomes, "injected_certificate_timeouts_s": timed_out,
            "injected_admission_denials_s": denials, "latest_replacement": latest_replacement}


def cruise_holds(manifest):
    transitions = manifest["observed_navigation"]["mission"]["transitions"]
    holds = [{"start_s": a["time_s"], "duration_s": b["time_s"] - a["time_s"],
              "trigger": a["reason"], "next_phase": b["to"]}
             for a, b in pairwise(transitions)
             if a["from"] == "NAVIGATE" and a["to"] == "HOVER" and b["to"] != "LAND"]
    return {"count": len(holds), "total_s": sum(h["duration_s"] for h in holds), "holds": holds}


def audit_trial(path, spec, role):
    m = read(path)
    p = m["known_map_protocol"]
    assert p["protocol_id"] == spec["protocol_id"]
    assert p["curve_experiment"] == {"role": role, "settings": spec["settings"]}
    assert m["dt_physics_s"] == .001
    assert m["observed_navigation"]["truth_geometry_input"] == "ABSENT_FROM_NAVIGATOR_INTERFACE"
    assert m["covariance_minimum_eigenvalue"] >= m["estimated_protocol"]["estimator"][
        "minimum_covariance_eigenvalue"]
    audit = audit_one(path, "stale_depth" if role == "stale_depth" else "nominal")
    chain = audit_handoffs(path, spec, m)
    replacement = chain.pop("latest_replacement")
    original = baseline(spec)
    holds = cruise_holds(m)
    if role == "nominal":
        gates = spec["acceptance_gates"]
        assert len(chain["longest_chain"]) >= gates["minimum_consecutive_active_splices"]
        window = chain["chain_window"]
        assert window["maximum_heading_change_deg"] >= gates["minimum_heading_change_deg"]
        assert window["minimum_reference_speed_mps"] >= gates["minimum_moving_window_speed_mps"]
        assert window["minimum_physical_speed_mps"] >= gates["minimum_moving_window_speed_mps"]
        assert holds["count"] < cruise_holds(original)["count"]
    elif role == "fallback":
        assert not chain["longest_chain"]
        assert len(chain["injected_certificate_timeouts_s"]) == 1
        assert len(chain["injected_admission_denials_s"]) >= 1
        for key in ("state_sha256", "sample_count", "final_state", "mission_physical_final",
                    "continuous_audit", "metrics", "estimation_metrics"):
            assert m[key] == original[key], f"Fallback changed frozen flight at {key}"
        assert sha(path.with_name("samples.csv")) == spec["fallback_baseline"]["samples_sha256"]
    else:
        assert len(chain["longest_chain"]) >= spec["settings"]["fault_after_consecutive_active_splices"]
        fault = m["observed_navigation"]["mission"]["fault"]
        assert fault["curve_certificate_sha256"] == replacement["certificate_sha256"]
        assert replacement["start_s"] < fault["time_s"] < replacement["start_s"] + replacement["duration_s"]
    return {**audit, **chain, "role": role, "manifest_sha256": sha(path), "cruise_holds": holds,
            "fallback_identical_to_frozen_curve_baseline": role == "fallback"}


def trial(spec, role, output):
    folder = output / role
    folder.mkdir()
    started = time.perf_counter()
    try:
        mission = ContinuousCurveMission(spec, role)
        run_scenario(mission.case["id"], estimated=True, mission=mission,
                     output_root=folder, measurement_noise=mission.protocol["measurement_noise"])
    except Exception:
        (folder / "flight-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    paths = list(folder.glob("*/manifest.json"))
    result = {"role": role, "manifest": str(paths[0]) if len(paths) == 1 else None,
              "wall_s": time.perf_counter() - started}
    write(folder / "trial.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    args = parser.parse_args()
    spec = read(SPEC)
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest, f"Frozen dependency changed: {relative}"
    original = baseline(spec)
    output = args.output_root.resolve() / ("continuous-curve-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    source = source_snapshot(ROOT, output / "source.zip")
    write(output / "source.json", source)
    print(json.dumps({"output": str(output)}), flush=True)
    trials = {}
    with ProcessPoolExecutor(max_workers=spec["workers"]) as pool:
        futures = {pool.submit(trial, spec, role, output): role for role in spec["roles"]}
        for future in as_completed(futures):
            result = future.result()
            trials[result["role"]] = result
            print(json.dumps(result), flush=True)
    source_check(output)
    results = []
    for role in spec["roles"]:
        item = trials[role]
        try:
            item.update(audit_trial(Path(item["manifest"]), spec, role))
        except Exception:
            (output / role / "audit-exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
            item["status"] = "FAIL"
        write(output / role / "result.json", item)
        results.append(item)
        print(json.dumps({"role": role, "status": item["status"]}), flush=True)
    passed = all(item["status"] == "PASS" for item in results)
    result = {"status": "CONTINUOUS_CURVE_PASS" if passed else "CONTINUOUS_CURVE_FAIL",
              "output": str(output), "source_commit": source["base_commit"],
              "protocol_sha256": sha(output / "protocol.json"),
              "source_zip_sha256": sha(output / "source.zip"),
              "baseline_cruise_holds": cruise_holds(original), "results": results}
    write(output / "result.json", result)
    print(json.dumps({"status": result["status"], "output": str(output)}), flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
