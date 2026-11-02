"""Declared actual low-speed curve flight and curved-family fault-stop experiment."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import time
import traceback
import uuid
import zipfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from numpy.polynomial import Polynomial

from core.contracts.depth_measurement import DepthFrame
from core.state import rotation_from_quaternion
from navigation.benchmark import run_scenario
from navigation.curve_mission import SPEC, CurveMission
from navigation.guarded_forest_development import configuration
from navigation.mission import MissionCoordinator
from navigation.observed_map import ObservedMap
from navigation.rolling_forest import ROOT
from navigation.unknown import navigator_settings
from tools.accept_rolling import closed_evidence, read, rows, sha
from tools.audit_bootstrap import audit as bootstrap_audit
from tools.audit_curve_certificate import power_matrix, verify
from tools.audit_mission import audit as mission_audit
from tools.audit_takeoff import audit as takeoff_audit
from visualization.journal import source_snapshot

LIMITS = {"speed_mps": .15, "acceleration_mps2": .15, "jerk_mps3": .3}


def at(record, t, order):
    start, duration, polys = record
    u = float(np.clip((t - start) / duration, 0, 1))
    return np.array([p.deriv(order)(u) for p in polys]) / duration**order


def replay(path):
    m = read(path)
    p = m["known_map_protocol"]
    space = ObservedMap(navigator_settings(p))
    packets = {x["sequence"]: x for x in rows(path.with_name("depth.jsonl"))}
    previous, takeoff_end, latest_curve = None, None, None
    curves, joins, fault_proof = [], [], None
    for e in rows(path.with_name("events.jsonl")):
        kind = e["kind"]
        if kind == "depth_map_update":
            packet = DepthFrame(**packets[e["frame_sequence"]])
            assert e["localization_source"] == "ESTIMATED" and packet.timestamp_s == e["time_s"]
            state = SimpleNamespace(position_world_m=np.array(e["position_used_enu_m"]),
                                    rotation_wb=rotation_from_quaternion(
                                        np.array(e["attitude_used_wxyz"])))
            space.update(packet, state, "ESTIMATED")
        elif kind == "bootstrap_certificate":
            assert space.bootstrap(p["navigation"]) == e["accepted"]
        elif kind == "mission_corridor" and e["accepted"]:
            start, end = np.array(e["start_enu_m"]), np.array(e["end_enu_m"])
            assert space.certify(start, end, 7)[0]
            if e["phase"] == "TAKEOFF":
                takeoff_end = end
        elif kind == "mission_transition" and e["reason"] == "TAKEOFF_REFERENCE_COMPLETE":
            space.spheres.append((takeoff_end, space.radius))
        elif kind in {"certified_local_plan", "rolling_plan_committed", "curve_plan_committed"}:
            if kind == "curve_plan_committed":
                proof = e["proof"]
                audit = verify(space, proof, LIMITS)
                controls = np.array(proof["controls_enu_m"])
                start, end = controls[0], controls[-1]
                coeff = power_matrix(5) @ controls
                duration = proof["duration_s"]
                record = (e["time_s"], duration, [Polynomial(coeff[:, a]) for a in range(3)])
                assert e["derived_chord_certificate"]
                space.certified_capsules.append((start.copy(), end.copy()))
                latest_curve = proof
                curves.append({"time_s": e["time_s"], "proof_sha256": proof["certificate_sha256"],
                               "audit": audit, "charged_polygon_m": e["charged_control_polygon_m"]})
                charge = float(np.linalg.norm(np.diff(controls, axis=0), axis=1).sum())
                assert abs(charge - e["charged_control_polygon_m"]) <= 1e-12
            else:
                start, end = np.array(e["start_enu_m"]), np.array(e["target_enu_m"])
                assert space.certify(start, end, 7)[0]
                d = float(np.linalg.norm(end - start))
                if kind == "certified_local_plan":
                    duration = max(1., 1.875 * d / .15,
                                   ((10 / np.sqrt(3)) * d / .15) ** .5,
                                   (60 * d / .3) ** (1 / 3))
                    duration = math.ceil(duration / .05) * .05
                    scalar = np.array([0., 0, 0, 10 * d, -15 * d, 6 * d])
                else:
                    duration, scalar = e["duration_s"], np.array(e["coefficients"])
                direction = (end - start) / d
                polys = [Polynomial(scalar * direction[a]) + start[a] for a in range(3)]
                record = (e["time_s"], duration, polys)
            space.spheres.append((end.copy(), space.radius))
            if previous is not None:
                error = max(float(np.max(np.abs(at(previous, e["time_s"], k)
                                                - at(record, e["time_s"], k)))) for k in range(3))
                assert error <= 1e-10, (e["time_s"], error)
                if kind == "curve_plan_committed":
                    assert np.linalg.norm(at(record, e["time_s"], 1)) > .001
                joins.append({"time_s": e["time_s"], "kind": kind, "pva_error_max": error})
            previous = record
        elif kind == "mission_fault" and e.get("certificate_model"):
            assert latest_curve is not None and previous is not None
            assert e["curve_certificate_sha256"] == latest_curve["certificate_sha256"]
            assert previous[0] <= e["time_s"] <= previous[0] + previous[1]
            position, velocity, acceleration = [at(previous, e["time_s"], k) for k in range(3)]
            expected = np.array([position, position + .4 * velocity,
                                 position + .8 * velocity + .2 * acceleration,
                                 position + velocity + acceleration / 3,
                                 position + velocity + acceleration / 3,
                                 position + velocity + acceleration / 3])
            actual = np.array(e["stop_control_points_enu_m"])
            assert np.max(np.abs(actual - expected)) <= 1e-10
            assert np.all(actual >= latest_curve["center_low_enu_m"])
            assert np.all(actual <= latest_curve["center_high_enu_m"])
            fault_proof = {"status": "PASS", "time_s": e["time_s"],
                           "maximum_stop_control_error_m": float(np.max(np.abs(actual - expected))),
                           "certificate_sha256": e["curve_certificate_sha256"]}
    assert len(curves) == m["observed_navigation"]["rolling"]["curve_commits"] >= 1
    return {"curves": curves, "joins": joins, "fault_family": fault_proof}


def audit_one(path, role):
    m = read(path)
    original = configuration("forest_l2_medium")[2]
    actual = m["known_map_protocol"]
    changes = sorted(k for k in set(actual) | set(original) if actual.get(k) != original.get(k))
    assert changes == ["clearance_audit_execution", "curve_experiment", "protocol_id", "reachable"]
    assert set(m["accepted_controller_sources"]) == {"ESTIMATED"}
    assert m["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    gates = {**m["protocol"]["gates"], **m["estimated_protocol"]["gates"]}
    for k, v in m["metrics"].items():
        if k in gates:
            assert v <= gates[k] + 1e-10
    for k, v in m["estimation_metrics"].items():
        assert v <= m["estimated_protocol"]["gates"][k] + 1e-10
    for k, v in LIMITS.items():
        assert m["metrics"]["reference_" + k] <= v + 1e-10
    digest, count, minimum = hashlib.sha256(), 0, math.inf
    with path.with_name("samples.csv").open(newline="") as poses, \
            path.with_name("clearance.csv").open(newline="") as clearances:
        clearance_rows = iter(csv.DictReader(clearances))
        for row in csv.DictReader(poses):
            count += 1
            clearance = next(clearance_rows)
            assert int(row["state_index"]) == count and int(clearance["step_index"]) == count - 1
            assert row["observation_source"] == "ESTIMATED"
            assert abs(float(row["sim_time_s"]) - count * .001) < 1e-10
            value = float(clearance["minimum_surface_clearance_lower_bound_m"])
            assert value >= actual["minimum_surface_clearance_m"] - 1e-10
            minimum = min(minimum, value)
            digest.update(np.array([float(row[k]) for k in (
                "px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz"
            )], dtype=np.float64).tobytes())
        assert next(clearance_rows, None) is None
    assert count == m["sample_count"] and digest.hexdigest() == m["state_sha256"]
    continuous = m["continuous_audit"]
    assert continuous["interval_count"] == count
    assert continuous["collision_count"] == continuous["clearance_violations"] == 0
    assert abs(minimum - continuous["minimum_surface_clearance_lower_bound_m"]) < 1e-12
    assert m["observed_navigation"]["executed_reference_length_m"] <= 20
    assert m["mission_physical_final"]["time_s"] <= 450
    proofs = replay(path)
    mission = m["observed_navigation"]["mission"]
    if role == "nominal":
        assert m["status"] == "COMPLETED" and m["completed_landing"]
        assert m["mission_physical_final"]["contact_pad_count"] == 4
        assert m["mission_physical_final"]["maximum_rotor_speed_radps"] < 1
        mission_proof = mission_audit(path)
    else:
        assert m["status"] == "FAILED" and not m["completed_landing"]
        fault = mission["fault"]
        assert fault["reason"] == "DEPTH_TIMESTAMP_REJECTED"
        assert fault["policy"] == "CERTIFIED_STOP_HOVER_THEN_TERMINATE"
        assert proofs["fault_family"]["status"] == "PASS"
        assert continuous["braking_displacement_m"] <= .5
        assert continuous["stop_dwell_completed_at_s"] - fault["time_s"] <= 5
        assert fault["hover_verified_at_s"] >= fault["time_s"] + 5 - 1e-10
        assert np.linalg.norm(m["final_state"][3:6]) <= .02
        state = "READY"
        for e in mission["transitions"]:
            assert e["from"] == state and e["to"] in MissionCoordinator.ALLOWED[state]
            state = e["to"]
        assert state == "FAILED"
        assert all(e["source"] == "ESTIMATED" for e in rows(path.with_name("controls.jsonl")))
        mission_proof = {"status": "PASS_CURVE_FAMILY_FAULT_STOP",
                         "braking_displacement_m": continuous["braking_displacement_m"],
                         "stop_dwell_completed_at_s": continuous["stop_dwell_completed_at_s"],
                         "hover_verified_at_s": fault["hover_verified_at_s"]}
    return {"role": role, "status": "PASS", "physical_status": m["status"],
            "manifest": str(path), "state_sha256": m["state_sha256"], "samples": count,
            "physical_final": m["mission_physical_final"], "metrics": m["metrics"],
            "rolling": m["observed_navigation"]["rolling"], "curve_audits": proofs,
            "mission_audit": mission_proof,
            "takeoff_audit": closed_evidence(path, "takeoff-schedule-evidence.json", takeoff_audit),
            "bootstrap_audit": closed_evidence(path, "bootstrap-proof-audit.json", bootstrap_audit)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    output = args.output_root.resolve() / ("curve-flight-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    (output / "protocol.json").write_bytes(SPEC.read_bytes())
    spec = read(SPEC)
    for relative, digest in spec["dependencies"].items():
        assert sha(ROOT / relative) == digest
    source = source_snapshot(ROOT, output / "source.zip")
    (output / "source.json").write_text(json.dumps(source, indent=2))
    print(json.dumps({"output": str(output)}), flush=True)
    trials = []
    for role in spec["roles"]:
        mission = CurveMission(role)
        started = time.perf_counter()
        try:
            run_scenario(mission.case["id"], estimated=True, mission=mission,
                         output_root=output / role,
                         measurement_noise=mission.protocol["measurement_noise"])
        except BaseException:
            (output / (role + "-exception.txt")).write_text(traceback.format_exc())
        paths = list((output / role).glob("*/manifest.json"))
        assert len(paths) == 1
        m = read(paths[0])
        trials.append({"role": role, "manifest": str(paths[0]), "physical_status": m["status"],
                       "wall_s": time.perf_counter() - started})
        (output / "trials.json").write_text(json.dumps(trials, indent=2))
        print(json.dumps(trials[-1]), flush=True)
        if role == "nominal" and m["status"] != "COMPLETED":
            raise RuntimeError("Nominal curve flight failed; fault unrun; raw evidence retained")
    with zipfile.ZipFile(output / "source.zip") as archive:
        for relative, digest in source["source_sha256"].items():
            assert hashlib.sha256(archive.read(relative)).hexdigest() == digest
            assert sha(ROOT / relative) == digest
    results = [audit_one(Path(t["manifest"]), t["role"]) for t in trials]
    result = {"status": "CURVED_CLOSED_LOOP_DEVELOPMENT_PASS", "date": "2026-11-02",
              "scope": spec["scope"], "results": results, "output": str(output),
              "source_zip_sha256": sha(output / "source.zip"),
              "runtime_sources_unchanged": True, "new_unity_mode_enabled": False}
    (output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"status": result["status"], "output": str(output)}), flush=True)


if __name__ == "__main__":
    main()
