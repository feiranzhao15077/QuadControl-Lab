"""Read-only predeclared corner proposals with full reference/brake-family witnesses."""

from __future__ import annotations

import argparse
import json
import math
import time
import uuid
import zipfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from core.contracts.depth_measurement import DepthFrame
from core.state import rotation_from_quaternion
from navigation.curve_certificate import brake_family, certify_family, family_bounds, make_curve
from navigation.observed_map import ObservedMap
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import Segment
from navigation.rolling import RollingSegment
from navigation.rolling_forest import ROOT
from navigation.unknown import navigator_settings
from tools.accept_rolling import read, rows, sha
from tools.audit_curve_certificate import verify
from visualization.journal import source_snapshot

SPEC = ROOT / "configs/autonomy/curve_certificate_v1.json"


def propose(observed, previous, state, t, goal, spec, planner):
    began = time.perf_counter()
    result = {"time_s": t, "accepted": False, "reason": "TRACKING_NOT_READY"}
    reference = previous.evaluate(t)
    result["reference_pva"] = {
        "position_enu_m": reference.position_ref_world_m.tolist(),
        "velocity_enu_mps": reference.velocity_ref_world_mps.tolist(),
        "acceleration_enu_mps2": reference.acceleration_ref_world_mps2.tolist(),
    }
    if np.linalg.norm(np.array(state[:3]) - reference.position_ref_world_m) > .03:
        return result
    try:
        path = plan_path(observed, previous.end_m, goal, planner)["lattice_path_enu_m"]
    except PlanningRejected as error:
        result["reason"] = "OBSERVED_PATH_" + error.reason
        return result
    result["observed_path_enu_m"] = path
    if len(path) < 2:
        result["reason"] = "NO_NEXT_LEG"
        return result
    target = np.array(path[1], float)
    outgoing = target - previous.end_m
    distance = np.linalg.norm(outgoing)
    incoming = previous.end_m - previous.start_m
    cosine = float(incoming @ outgoing / (np.linalg.norm(incoming) * distance))
    result.update(target_enu_m=target.tolist(), heading_cosine=cosine)
    if abs(distance - spec["outgoing_distance_m"]) > 1e-10 or not -1e-10 <= cosine < 1 - 1e-9:
        result["reason"] = "NO_ADMISSIBLE_IMMEDIATE_CORNER"
        return result
    limits = spec["reference_limits"]
    minimum = max(1., float(np.linalg.norm(target - reference.position_ref_world_m))
                  / limits["speed_mps"])
    first = math.ceil(minimum / spec["duration_tick_s"])
    candidate = None
    for tick in range(first, first + spec["maximum_duration_ticks"]):
        if time.perf_counter() - began >= spec["planner_timeout_s"]:
            result["reason"] = "DURATION_TIME_BUDGET"
            return result
        curve = make_curve(reference, t, target, tick * spec["duration_tick_s"])
        movement = curve.motion_bounds()
        if any(movement[k] > limits[k] for k in limits):
            continue
        braking = family_bounds(brake_family(curve, spec["stop_duration_s"]),
                               spec["stop_duration_s"])
        if all(braking[k] <= limits[k] for k in limits):
            candidate = curve
            break
    if candidate is None:
        result["reason"] = "NO_DYNAMICS_FEASIBLE_CURVE"
        return result
    remaining = max(0., spec["planner_timeout_s"] - (time.perf_counter() - began))
    before = (observed.revision, len(observed.spheres), len(observed.certified_capsules))
    proof = certify_family(observed, candidate, stop_s=spec["stop_duration_s"], limits=limits,
                           depth=spec["spatial_depth"], max_cells=spec["maximum_checked_cells"],
                           timeout_s=remaining)
    assert before == (observed.revision, len(observed.spheres), len(observed.certified_capsules))
    result.update(accepted=proof["accepted"], reason=proof["reason"], proof=proof,
                  proposal_wall_s=time.perf_counter() - began)
    if proof["accepted"]:
        try:
            result["independent_audit"] = verify(observed, proof, limits)
        except Exception as error:
            result["independent_audit"] = {"status": "FAIL", "reason": repr(error)}
    return result


def study(spec, journal):
    path = Path(spec["input_manifest"])
    m = read(path)
    p = navigator_settings(m["known_map_protocol"])
    assert m["observation_source"] == "ESTIMATED"
    limits = {**m["protocol"]["reference_limits"],
              **m["known_map_protocol"]["reference_limit_overrides"]}
    assert limits == spec["reference_limits"]
    assert m["known_map_protocol"]["mission"]["stop_duration_s"] == spec["stop_duration_s"]
    observed = ObservedMap(p)
    goal = np.array(m["known_map_protocol"]["reachable"][0]["goal_m"])
    wanted = {round(t, 9) for t in spec["candidate_times_s"]}
    estimates = {round(e["time_s"], 9): e["estimate_state"]
                 for e in rows(path.with_name("estimation.jsonl"))
                 if round(e["time_s"], 9) in wanted}
    packets = {e["sequence"]: e for e in rows(path.with_name("depth.jsonl"))}
    previous, takeoff_end = None, None
    results = []
    for e in rows(path.with_name("events.jsonl")):
        kind = e["kind"]
        if kind == "depth_map_update":
            packet = DepthFrame(**packets[e["frame_sequence"]])
            assert packet.timestamp_s == e["time_s"] and e["localization_source"] == "ESTIMATED"
            pose = SimpleNamespace(position_world_m=np.array(e["position_used_enu_m"]),
                                   rotation_wb=rotation_from_quaternion(
                                       np.array(e["attitude_used_wxyz"])))
            observed.update(packet, pose, "ESTIMATED")
        elif kind == "bootstrap_certificate":
            assert observed.bootstrap(p["navigation"]) == e["accepted"]
        elif kind == "mission_corridor" and e["accepted"]:
            start, end = np.array(e["start_enu_m"]), np.array(e["end_enu_m"])
            assert observed.certify(start, end, p["navigation"]["certificate_subdivision_depth"])[0]
            if e["phase"] == "TAKEOFF":
                takeoff_end = end
        elif kind == "mission_transition" and e["reason"] == "TAKEOFF_REFERENCE_COMPLETE":
            observed.spheres.append((takeoff_end, observed.radius))
        elif kind in {"certified_local_plan", "rolling_plan_committed"}:
            start, end = np.array(e["start_enu_m"]), np.array(e["target_enu_m"])
            assert observed.certify(start, end, p["navigation"]["certificate_subdivision_depth"])[0]
            observed.spheres.append((end, observed.radius))
            d = float(np.linalg.norm(end - start))
            if kind == "certified_local_plan":
                duration = max(1., 1.875 * d / limits["speed_mps"],
                               ((10 / np.sqrt(3)) * d / limits["acceleration_mps2"]) ** .5,
                               (60 * d / limits["jerk_mps3"]) ** (1 / 3))
                previous = Segment(e["time_s"], math.ceil(duration / .05) * .05,
                                   start, end, "NAVIGATE")
            else:
                previous = RollingSegment(e["time_s"], e["duration_s"], start, end,
                                          (end - start) / d, np.array(e["coefficients"]),
                                          np.array(e["bernstein_control_distances_m"]))
        elif kind == "rolling_attempt" and round(e["time_s"], 9) in wanted:
            assert not e["accepted"] and e["source"] == "ESTIMATED" and previous is not None
            result = propose(observed, previous, estimates[round(e["time_s"], 9)], e["time_s"],
                             goal, spec, p["planner"])
            results.append(result)
            journal.write(json.dumps(result, allow_nan=False) + "\n")
            journal.flush()
            print(json.dumps({k: result[k] for k in ("time_s", "accepted", "reason")}), flush=True)
    assert [round(r["time_s"], 9) for r in results] == spec["candidate_times_s"]
    return results


def check_inputs(spec):
    folder = Path(spec["input_manifest"]).parent
    for name, digest in spec["inputs_sha256"].items():
        assert sha(folder / name) == digest, f"Recorded input changed: {name}"
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest, f"Frozen dependency changed: {relative}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    output = args.output_root.resolve() / ("curve-certificate-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    spec = read(SPEC)
    check_inputs(spec)
    source = source_snapshot(ROOT, output / "source.zip")
    (output / "source.json").write_text(json.dumps(source, indent=2))
    print(json.dumps({"output": str(output)}), flush=True)
    with (output / "cases.jsonl").open("x", encoding="utf-8") as journal:
        results = study(spec, journal)
    check_inputs(spec)
    with zipfile.ZipFile(output / "source.zip") as archive:
        for relative, digest in source["source_sha256"].items():
            assert sha(ROOT / relative) == digest
            assert sha_bytes(archive.read(relative)) == digest
    passed = all(not r["accepted"] or r["independent_audit"]["status"] == "PASS" for r in results)
    result = {"status": "CURVE_CERTIFICATE_FOUNDATION_PASS" if passed else "FAIL_INDEPENDENT_AUDIT",
              "date": "2026-11-02",
              "scope": spec["scope"], "results": results, "output": str(output),
              "accepted_record_cases": sum(r["accepted"] for r in results),
              "new_physical_flights": 0, "curved_live_mode_enabled": False,
              "recorded_inputs_unchanged": True, "runtime_sources_unchanged": True,
              "protocol_sha256": sha(output / "protocol.json"),
              "source_zip_sha256": sha(output / "source.zip")}
    (output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k: result[k] for k in ("status", "accepted_record_cases", "output")}),
          flush=True)
    if not passed:
        raise SystemExit(1)


def sha_bytes(data):
    import hashlib

    return hashlib.sha256(data).hexdigest()


if __name__ == "__main__":
    main()
