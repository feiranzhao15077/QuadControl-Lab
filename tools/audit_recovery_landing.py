"""Audit sensor-only descent admission and independently check physical landing."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from core.contracts.depth_measurement import DepthFrame
from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from core.params import load_params
from core.state import QuadState
from estimation.navigation.filter import AidedInertialEstimator
from navigation.ground import CompliantGround
from navigation.observed_map import ObservedMap
from tools.audit_position_recovery import read_samples

ROOT = Path(__file__).resolve().parents[1]


def verify_independent_clearance(values, manifest, folder):
    """Use the 1-Lipschitz point-box distance for a conservative chord bound."""
    p = manifest["mission_protocol"]
    world = json.loads((folder / "audit-world.json").read_text(encoding="utf-8"))
    ground = manifest["protocol"]["ground"]
    params = load_params(ROOT / "configs/quad_params.yaml")
    initial = np.array(manifest["scenario"]["initial_position_m"], dtype=float)
    initial[2] = (
        ground["height_m"]
        + ground["leg_height_m"]
        - params.body.mass_kg * params.environment.gravity_mps2 / ground["total_stiffness_Npm"]
    )
    starts = np.vstack((initial, values[:-1, :3]))
    ends = values[:, :3]
    length = np.linalg.norm(ends - starts, axis=1)
    bound = np.full(len(values), np.inf)
    for box in world["obstacles"]:
        low, high = np.array(box["min_enu_m"]), np.array(box["max_enu_m"])
        d1 = np.linalg.norm(np.maximum(np.maximum(low - starts, starts - high), 0), axis=1)
        d2 = np.linalg.norm(np.maximum(np.maximum(low - ends, ends - high), 0), axis=1)
        bound = np.minimum(bound, np.maximum(d1, d2) - length)
    low, high = np.array(p["world_min_enu_m"]), np.array(p["world_max_enu_m"])
    for axis in (0, 1):
        bound = np.minimum(bound, np.minimum(starts[:, axis], ends[:, axis]) - low[axis])
    for axis in (0, 1, 2):
        bound = np.minimum(bound, high[axis] - np.maximum(starts[:, axis], ends[:, axis]))
    recorded = np.loadtxt(folder / "clearance.csv", delimiter=",", skiprows=1)
    assert len(recorded) == len(values)
    assert np.array_equal(recorded[:, 0], np.arange(len(values)))
    conservative = bound - p["body_envelope_radius_m"] - recorded[:, 2]
    assert np.all(conservative >= p["minimum_surface_clearance_m"] - 1e-10)
    return float(conservative.min())


def reconstruct_backup(manifest, folder, events):
    settings = manifest["mission_protocol"]["position_recovery"]
    source_records = [
        json.loads(s) for s in (folder / "backup-position.jsonl").read_text().splitlines()
    ]
    source = {round(row["time_s"], 6): row for row in source_records}
    assert len(source) == len(source_records)
    rng = np.random.Generator(np.random.PCG64(settings["backup_seed"]))
    noise = {
        round(row["time_s"], 6): rng.normal(0.0, settings["backup_position_std_m"], 3)
        for row in source_records
    }
    config = dict(manifest["estimated_protocol"]["estimator"])
    config.pop("delayed_position_fusion", None)
    oracle = AidedInertialEstimator(config)
    rows = [json.loads(s) for s in (folder / "estimation.jsonl").read_text().splitlines()]
    by_time = {}
    selected = generated = 0
    switches = [e for e in events if e["kind"] == "position_failover"]
    assert len(switches) == 1
    switch = switches[0]["time_s"]
    for i, row in enumerate(rows):
        t, key = row["time_s"], round(row["time_s"], 6)
        by_time[key] = row
        fix = source.get(key)
        position = None
        if fix and not fix["dropped"]:
            assert fix["source"] == "SIMULATED_BACKUP_POSITION_FIX"
            expected = np.array(row["truth_state_audit_only"][:3]) + noise[key]
            np.testing.assert_array_equal(expected, fix["position_enu_m"])
            position = PositionFix(t, fix["position_enu_m"])
            generated += 1
        imu = ImuMeasurement(t, row["imu_gyro"], row["imu_specific_force"])
        heading = HeadingFix(t, row["heading_fix"]) if row["heading_fix"] is not None else None
        packet = NavigationMeasurements(
            imu,
            position,
            heading,
            row["integrated_interval_s"],
            row["delta_velocity_body_mps"],
            row["delta_angle_body_rad"],
        )
        estimate = (
            oracle.initialize(packet, stationary_prior=True) if i == 0 else oracle.update(packet)
        )
        if row["navigation_estimate_origin"] == "BACKUP":
            assert t >= switch - 1e-12
            np.testing.assert_array_equal(estimate.state.as_vector(), row["estimate_state"])
            np.testing.assert_array_equal(np.diag(oracle.covariance), row["covariance_diagonal"])
            selected += 1
        else:
            assert row["navigation_estimate_origin"] == "PRIMARY" and t < switch
    assert selected > 0
    return by_time, generated, selected, switch


def reconstruct_map(manifest, folder, events, estimates, map_type=ObservedMap):
    """Rebuild recorded depth/pose evidence and re-evaluate each published certificate."""
    protocol = manifest["mission_protocol"]
    mapping = map_type(protocol)
    packets = {
        row["sequence"]: row
        for row in (json.loads(s) for s in (folder / "depth.jsonl").read_text().splitlines())
    }
    takeoff_end = None
    emergency_certificate = None
    scan_event = None
    updates = 0
    for event in events:
        kind = event["kind"]
        if kind == "depth_map_update":
            packet_data = packets[event["frame_sequence"]]
            assert packet_data["source"] == protocol["sensor"]["source"]
            assert not {"truth_origin_enu_m", "obstacles", "first_hit_ids"} & packet_data.keys()
            packet = DepthFrame(**packet_data)
            estimate = estimates[round(event["time_s"], 6)]
            np.testing.assert_array_equal(
                event["position_used_enu_m"], estimate["estimate_state"][:3]
            )
            np.testing.assert_array_equal(
                event["attitude_used_wxyz"], estimate["estimate_state"][6:10]
            )
            state = QuadState(
                np.array(event["position_used_enu_m"]),
                np.zeros(3),
                np.array(event["attitude_used_wxyz"]),
                np.zeros(3),
            )
            assert [list(cell) for cell in mapping.update(packet, state, "ESTIMATED")] == event[
                "new_voxels"
            ]
            updates += 1
        elif kind == "bootstrap_certificate" and event["accepted"]:
            assert mapping.bootstrap(protocol["navigation"])
        elif kind == "mission_corridor":
            accepted, _ = mapping.certify(
                event["start_enu_m"],
                event["end_enu_m"],
                protocol["navigation"]["certificate_subdivision_depth"],
            )
            assert accepted == event["accepted"]
            if event["phase"] == "TAKEOFF":
                takeoff_end = np.array(event["end_enu_m"])
            if event["phase"] == "EMERGENCY_LAND":
                emergency_certificate = event
        elif kind == "mission_transition" and event["from"] == "TAKEOFF" and event["to"] == "HOVER":
            assert takeoff_end is not None
            mapping.spheres.append((takeoff_end.copy(), mapping.radius))
        elif kind == "certified_local_plan":
            accepted, _ = mapping.certify(
                event["start_enu_m"],
                event["target_enu_m"],
                protocol["navigation"]["certificate_subdivision_depth"],
            )
            assert accepted
        elif kind == "emergency_landing_scan":
            assert scan_event is None and len(event["views"]) == 24
            ids = {row["sequence"] for row in event["views"]}
            assert ids == {view.packet.sequence for view in mapping.evidence_views}
            assert all(
                event["stable_since_s"] - 1e-10 <= row["time_s"] <= event["time_s"]
                and event["time_s"] - row["time_s"] <= 1.25 + 1e-10
                for row in event["views"]
            )
            scan_event = event
    assert updates == manifest["observed_navigation"]["depth_frames"]
    assert len(mapping.cells) == manifest["observed_navigation"]["observed_voxels"]
    return emergency_certificate, scan_event, updates


def audit(path, baseline=None, *, map_type=ObservedMap, allow_primary_scan=False):
    path = Path(path)
    manifest = json.loads(path.read_text(encoding="utf-8"))
    folder = path.parent
    protocol = manifest["mission_protocol"]
    task = protocol["recovery_landing_task"]
    assert manifest["status"] == "FAILED" and set(manifest["accepted_controller_sources"]) == {
        "ESTIMATED"
    }
    values = read_samples(folder / "samples.csv")
    assert len(values) == manifest["sample_count"] and len(values) > 0
    prefix_identical = None
    if baseline is not None:
        baseline = Path(baseline)
        prior = json.loads(baseline.read_text(encoding="utf-8"))
        assert manifest["physical_state_authority"] == prior["physical_state_authority"]
        assert protocol["forest_spec_sha256"] == prior["mission_protocol"]["forest_spec_sha256"]
        old = read_samples(baseline.parent / "samples.csv")
        assert len(values) >= 60000 and len(old) >= 60000
        prefix_identical = np.array_equal(values[:60000], old[:60000])
        if not task["blocked_landing"]:
            assert prefix_identical
    clearance = verify_independent_clearance(values, manifest, folder)
    max_speed = float(np.linalg.norm(values[:, 3:6], axis=1).max())
    assert max_speed <= 0.25 + 1e-10
    physical_ground = CompliantGround(
        manifest["protocol"]["ground"], load_params(ROOT / "configs/quad_params.yaml").body.mass_kg
    )
    contact = np.zeros(len(values), dtype=bool)
    near = np.flatnonzero(
        values[:, 2] <= physical_ground.config["height_m"] + np.linalg.norm(physical_ground.pads[0])
    )
    for i in near:
        contact[i] = np.any(physical_ground.contact(QuadState.from_vector(values[i]))[1] > 1e-6)
    accelerations = (
        np.linalg.norm(np.diff(values[:, 3:6], axis=0), axis=1) / manifest["dt_physics_s"]
    )
    airborne = ~(contact[1:] | contact[:-1])
    max_acceleration = float(accelerations[airborne].max())
    assert max_acceleration <= 0.5 + 1e-10
    assert manifest["estimation_metrics"]["estimate_position_max_m"] <= 0.05
    continuous = manifest["continuous_audit"]
    assert continuous["interval_count"] == len(values)
    assert continuous["collision_count"] == continuous["clearance_violations"] == 0
    events = [json.loads(s) for s in (folder / "events.jsonl").read_text().splitlines()]
    controls = [json.loads(s) for s in (folder / "controls.jsonl").read_text().splitlines()]
    assert all(row["source"] == "ESTIMATED" for row in controls)
    estimates, fixes, selected, switch = reconstruct_backup(manifest, folder, events)
    cert, scan, updates = reconstruct_map(manifest, folder, events, estimates, map_type)
    report = manifest["position_recovery_report"]
    assert report["primary_status"] == "INVALID" and report["active"] == "BACKUP"
    assert all(
        row.get("navigation_estimate_origin") == "BACKUP"
        for row in controls
        if row["time_s"] >= switch and row["armed"]
    )
    mission = manifest["observed_navigation"]["mission"]
    failure = mission["fault"]
    stop = np.array(failure["stop_control_points_enu_m"])
    start, end = (
        np.array(failure["certificate_start_enu_m"]),
        np.array(failure["certificate_end_enu_m"]),
    )
    delta = end - start
    squared = float(delta @ delta)
    assert squared > 0
    parameter = (stop - start) @ delta / squared
    assert np.all(parameter >= -1e-9) and np.all(parameter <= 1 + 1e-9)
    assert np.max(np.linalg.norm(stop - start - parameter[:, None] * delta, axis=1)) < 1e-9
    outcome = task["expectation"]
    if scan is not None:
        for index in range(round(scan["stable_since_s"] * 100), round(scan["time_s"] * 100) + 1):
            row = estimates[round(index / 100, 6)]
            expected_origin = "PRIMARY" if allow_primary_scan and index / 100 < switch else "BACKUP"
            assert row["navigation_estimate_origin"] == expected_origin
            assert np.linalg.norm(np.array(row["estimate_state"][3:6])) <= 0.02 + 1e-10
            assert np.linalg.norm(np.array(row["estimate_state"][:3]) - stop[-1]) <= 0.03 + 1e-10

    if outcome == "CERTIFIED_LAND_FAILED_MISSION":
        assert cert is not None and cert["accepted"] and scan is not None
        assert mission["state"] == "FAILED" and manifest["completed_landing"]
        assert failure["policy"] == "CERTIFIED_STOP_SCAN_LAND_THEN_FAILED"
        assert continuous["braking_displacement_m"] <= 0.5
        assert continuous["stop_dwell_completed_at_s"] - failure["time_s"] <= 5.0
        assert manifest["disarmed_at_s"] is not None
        penetration, normal, _ = physical_ground.contact(QuadState.from_vector(values[-1]))
        assert np.sum(normal > 1e-6) >= 2 and np.max(penetration) <= 0.01
        assert np.linalg.norm(values[-1, 3:6]) <= 0.05
        assert manifest["mission_physical_final"]["maximum_rotor_speed_radps"] < 1.0
        assert manifest["metrics"]["landing_contact_speed_mps"] <= 0.15
        assert manifest["metrics"]["tracking_max_m"] <= 0.10
        assert manifest["metrics"]["maximum_airborne_acceleration_mps2"] <= 0.5
        assert manifest["metrics"]["maximum_pad_penetration_m"] <= 0.01
    else:
        assert not manifest["completed_landing"]
        if outcome == "UNCERTIFIED_DESCENT_REFUSAL":
            assert cert is not None and not cert["accepted"] and scan is not None
            assert failure["terminal_reason"] == "EMERGENCY_LAND_CORRIDOR_UNCERTIFIED"
            rejection_time = failure["terminal_time_s"]
            assert not any(e["to"] == "LAND" for e in mission["transitions"])
        elif outcome == "STALE_DEPTH_REFUSAL":
            assert failure["terminal_reason"] == "DEPTH_STALE_OR_MISSING"
            rejection_time = failure["terminal_time_s"]
            assert not any(e["to"] == "LAND" for e in mission["transitions"])
        else:
            assert outcome == "BACKUP_LOSS_REFUSAL_DURING_LAND" and mission["state"] == "LAND"
            assert cert is not None and cert["accepted"]
            rejected = [e for e in events if e["kind"] == "sensor_rejected"]
            assert len(rejected) == 1 and report["backup_status"] == "INVALID"
            rejection_time = rejected[0]["time_s"]
        assert len(values) == round(rejection_time / manifest["dt_physics_s"])
        assert all(row["time_s"] < rejection_time for row in controls)
    return {
        "status": "PASS",
        "case_id": task["id"],
        "expectation": outcome,
        "source_manifest_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "physical_status": manifest["status"],
        "physical_landing": manifest["completed_landing"],
        "final_time_s": manifest["mission_physical_final"]["time_s"],
        "prefix_intervals_compared": 60000 if baseline is not None else 0,
        "prefix_identical": prefix_identical,
        "full_state_sha256": manifest["state_sha256"],
        "backup_fixes_reconstructed": fixes,
        "backup_estimates_reconstructed": selected,
        "map_updates_reconstructed": updates,
        "descent_certificate": cert,
        "scan_event": scan,
        "independent_minimum_clearance_m": clearance,
        "maximum_speed_mps": max_speed,
        "maximum_position_estimation_error_m": manifest["estimation_metrics"][
            "estimate_position_max_m"
        ],
        "maximum_airborne_acceleration_mps2": max_acceleration,
        "maximum_tracking_error_m": manifest["metrics"].get("tracking_max_m"),
        "landing_contact_speed_mps": manifest["metrics"].get("landing_contact_speed_mps"),
        "maximum_pad_penetration_m": manifest["metrics"].get("maximum_pad_penetration_m"),
        "final_rotor_speed_radps": manifest["mission_physical_final"]["maximum_rotor_speed_radps"],
        "final_contact_pads": manifest["mission_physical_final"]["contact_pad_count"],
        "final_speed_mps": float(np.linalg.norm(values[-1, 3:6])),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = audit(args.manifest, args.baseline)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
