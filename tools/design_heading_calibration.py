"""Freeze bounded reference screening and one known-map physical tracking probe."""

import argparse
import csv
import hashlib
import json
import uuid
import zipfile
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT, run_scenario
from navigation.heading_calibration_design import (
    CalibrationPlan,
    analytic_limits,
    geometry_bound,
    nominal_sensors,
    predict_windows,
    segment_duration,
)
from navigation.known_map import KnownMapMission
from navigation.recovery_independent import configuration
from navigation.world import ContinuousAudit, World

SPEC = ROOT / "configs/autonomy/heading_calibration_design_v1.json"


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1048576), b""):
            h.update(chunk)
    return h.hexdigest()


class ProbeMission(KnownMapMission):
    def reference(self, initial_position, base):
        probe = self.planning["probe"]
        return CalibrationPlan(
            initial_position, probe["distance_m"], 1, probe["segment_duration_s"], probe["hold_s"]
        )


def audit_probe(folder, manifest, plan, spec):
    """Recompute physical speed/accel/tracking and attitude from committed CSV."""
    maximum_speed = maximum_accel = maximum_tracking = 0.0
    previous_v, previous_t = np.zeros(3), 0.0
    states, state_hash = {}, hashlib.sha256()
    with (folder / "samples.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            t = float(row["sim_time_s"])
            state = np.array(
                [
                    float(row[k])
                    for k in [
                        "px",
                        "py",
                        "pz",
                        "vx",
                        "vy",
                        "vz",
                        "qw",
                        "qx",
                        "qy",
                        "qz",
                        "wx",
                        "wy",
                        "wz",
                    ]
                ]
            )
            state_hash.update(state.tobytes())
            states[round(t, 9)] = state
            maximum_speed = max(maximum_speed, float(np.linalg.norm(state[3:6])))
            maximum_accel = max(
                maximum_accel, float(np.linalg.norm(state[3:6] - previous_v) / (t - previous_t))
            )
            maximum_tracking = max(
                maximum_tracking,
                float(np.linalg.norm(state[:3] - plan.at(t)[1].position_ref_world_m)),
            )
            previous_v, previous_t = state[3:6], t
    attitude_errors, max_position_error = [], 0.0
    with (folder / "estimation.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            t = row["time_s"]
            if t == 0:
                continue
            truth = states[round(t, 9)]
            estimate = np.array(row["estimate_state"])
            max_position_error = max(
                max_position_error, float(np.linalg.norm(estimate[:3] - truth[:3]))
            )
            dot = abs(float(estimate[6:10] @ truth[6:10]))
            attitude_errors.append(float(np.degrees(2 * np.arccos(np.clip(dot, 0.0, 1.0)))))
    min_clearance = float("inf")
    with (folder / "clearance.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            min_clearance = min(
                min_clearance, float(row["minimum_surface_clearance_lower_bound_m"])
            )
    values = {
        "maximum_speed_mps": maximum_speed,
        "maximum_airborne_acceleration_mps2": maximum_accel,
        "maximum_tracking_error_m": maximum_tracking,
        "maximum_position_estimate_error_m": max_position_error,
        "maximum_attitude_estimation_error_deg": max(attitude_errors),
        "maximum_attitude_estimation_rms_deg": float(np.sqrt(np.mean(np.square(attitude_errors)))),
    }
    failures = [name for name, value in values.items() if value > spec["probe_gates"][name] + 1e-10]
    if min_clearance < spec["minimum_surface_clearance_m"]:
        failures.append("continuous_clearance")
    if state_hash.hexdigest() != manifest["state_sha256"]:
        failures.append("physical_state_digest")
    if manifest["accepted_controller_sources"] != {
        "ESTIMATED": manifest["accepted_controller_count"]
    }:
        failures.append("controller_source")
    if manifest["status"] != "COMPLETED":
        failures.append("runner_status")
    return {
        "status": "PROBE_AUDIT_PASS" if not failures else "PROBE_AUDIT_FAIL",
        "failures": failures,
        **values,
        "minimum_surface_clearance_lower_bound_m": min_clearance,
        "physical_state_sha256": state_hash.hexdigest(),
        "scope": (
            "AIRBORNE_INITIAL_STATE_SINGLE_CYCLE_KNOWN_MAP_TRACKING; "
            "not takeoff, landing, full calibration or observed-map mission"
        ),
    }


def tracking_probe(selected, base_protocol, case, world, spec, folder):
    protocol = {
        k: base_protocol[k]
        for k in [
            "world_min_enu_m",
            "world_max_enu_m",
            "body_envelope_radius_m",
            "minimum_surface_clearance_m",
            "tracking_budget_m",
            "braking_reserve_m",
        ]
    }
    protocol.update(
        protocol_id=spec["protocol_id"],
        flight_gate_overrides={
            "tracking_max_m": 0.1,
            "maximum_speed_mps": 0.25,
            "reference_speed_mps": 0.18,
            "reference_acceleration_mps2": 0.15,
            "reference_jerk_mps3": 0.3,
        },
        reference_limit_overrides=spec["reference_limits"],
        estimator_noise_matching={"enabled": True},
        heading_perturbation=spec["heading_perturbation"],
    )
    scene, scene_hash = world.payload([case["start_m"]])
    scenario = {
        "id": "heading-calibration-single-cycle-probe",
        "initial_position_m": case["start_m"],
        "initial_velocity_mps": [0.0, 0.0, 0.0],
        "start_on_ground": False,
        "waypoints_m": [case["start_m"]],
        "hold_s": 2.0,
        "land": False,
    }
    probe = {
        "distance_m": selected["distance_m"],
        "segment_duration_s": selected["segment_duration_s"],
        "hold_s": spec["hold_s"],
    }
    mission = ProbeMission(
        scenario, world, {"probe": probe}, protocol, scene, scene_hash, ContinuousAudit(world)
    )
    result = run_scenario(
        scenario["id"],
        output_root=folder / "physical-probe",
        estimated=True,
        mission=mission,
        measurement_noise=spec["measurement_noise"],
    )
    path = Path(result["manifest"])
    manifest = json.loads(path.read_text())
    plan = CalibrationPlan(
        case["start_m"], probe["distance_m"], 1, probe["segment_duration_s"], spec["hold_s"]
    )
    audit = audit_probe(path.parent, manifest, plan, spec)
    return {
        "manifest": str(path),
        "manifest_sha256": digest(path),
        "runner_status": result["status"],
        "audit": audit,
    }


def run(output_root):
    spec = json.loads(SPEC.read_text())
    folder = output_root / ("design-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "controllers", "simulation", "estimation", "navigation")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / p
        for p in [
            "tools/design_heading_calibration.py",
            "tests/unit/test_heading_calibration_design.py",
            "docs/navigation/heading_calibration_design_protocol.md",
            "requirements-autonomy.lock.txt",
            "results/autonomy/heading_observability_summary.json",
        ]
    ]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    manifest = {
        "status": "RUNNING",
        "protocol": spec,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "candidates": [],
    }
    target = folder / "manifest.json"

    def save():
        target.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    save()
    print(folder, flush=True)
    try:
        _, _, protocol, case, _ = configuration(spec["base_case_id"])
        world = World(case, protocol)
        cfg = json.loads(
            (ROOT / "configs/autonomy/heading_observability_fullrate_v1.json").read_text()
        )["calibration"]
        for distance in spec["excursions_m"]:
            duration = segment_duration(distance, spec["reference_limits"], spec["reference_dt_s"])
            plan = CalibrationPlan(
                case["start_m"], distance, max(spec["cycles"]), duration, spec["hold_s"]
            )
            geometry = geometry_bound(plan, world)
            if not geometry["known_map_envelope_free"]:
                manifest["candidates"].append(
                    {"distance_m": distance, "geometry": geometry, "status": "GEOMETRY_REJECTED"}
                )
                save()
                continue
            samples = nominal_sensors(plan, cfg, spec["imu_dt_s"])
            windows = predict_windows(
                samples, cfg, [spec["hold_s"] + 4 * n * duration for n in spec["cycles"]]
            )
            for n, prediction in zip(spec["cycles"], windows, strict=True):
                manifest["candidates"].append(
                    {
                        "distance_m": distance,
                        "cycles": n,
                        "segment_duration_s": duration,
                        "reference_bounds": analytic_limits(distance, duration),
                        "geometry": geometry,
                        **prediction,
                    }
                )
            save()
            print(
                "excursion",
                distance,
                [(x["end_s"], x["predicted_local_95_halfwidth_rad"]) for x in windows],
                flush=True,
            )
        feasible = [x for x in manifest["candidates"] if x.get("precision_pass")]
        pool = feasible or [x for x in manifest["candidates"] if "end_s" in x]
        if not pool:
            raise ValueError("No geometrically admissible reference")
        selected = min(
            pool,
            key=(lambda x: (x["end_s"], x["distance_m"]))
            if feasible
            else (lambda x: (x["predicted_local_95_halfwidth_rad"], x["end_s"])),
        )
        manifest["selected_candidate"] = selected
        manifest["full_calibration_precision_predicted"] = bool(feasible)
        manifest["selection_policy"] = (
            "Shortest precision-passing candidate; "
            "else best halfwidth for one-cycle tracking probe only"
        )
        save()
        print("single-cycle probe", selected["distance_m"], flush=True)
        manifest["probe"] = tracking_probe(selected, protocol, case, world, spec, folder)
        manifest["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
        passed = (
            manifest["probe"]["audit"]["status"] == "PROBE_AUDIT_PASS"
            and manifest["source_unchanged"]
        )
        manifest["status"] = (
            "BOUNDED_DESIGN_AND_TRACKING_PASS" if passed else "BOUNDED_DESIGN_OR_TRACKING_FAIL"
        )
    except Exception as error:
        manifest["status"], manifest["error"] = "DESIGN_ERROR", repr(error)
        save()
        raise
    save()
    print(manifest["status"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
