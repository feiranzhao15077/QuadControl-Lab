"""Independently reconstruct backup measurements, EKF and physical fault response."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from core.params import load_params
from core.state import QuadState
from estimation.navigation.filter import AidedInertialEstimator
from navigation.ground import CompliantGround
from tools.audit_mission import audit as audit_mission

ROOT = Path(__file__).resolve().parents[1]


def read_samples(path):
    with path.open(newline="", encoding="utf-8") as stream:
        rows = csv.DictReader(stream)
        columns = ["px", "py", "pz", "vx", "vy", "vz", "qw", "qx", "qy", "qz", "wx", "wy", "wz"]
        values = []
        for row in rows:
            assert row["observation_source"] == "ESTIMATED"
            values.append([float(row[k]) for k in columns])
    return np.asarray(values, dtype=float)


def audit(path, baseline):
    path, baseline = Path(path), Path(baseline)
    manifest = json.loads(path.read_text(encoding="utf-8"))
    prior = json.loads(baseline.read_text(encoding="utf-8"))
    folder = path.parent
    protocol = manifest["mission_protocol"]
    task, settings = protocol["recovery_task"], protocol["position_recovery"]
    assert manifest["status"] == "FAILED" and not manifest["completed_landing"]
    assert set(manifest["accepted_controller_sources"]) == {"ESTIMATED"}
    assert manifest["physical_state_authority"] == prior["physical_state_authority"]
    assert protocol["forest_spec_sha256"] == prior["mission_protocol"]["forest_spec_sha256"]

    values = read_samples(folder / "samples.csv")
    previous = read_samples(baseline.parent / "samples.csv")
    prefix_count = 60000
    assert len(values) >= prefix_count and len(previous) >= prefix_count
    np.testing.assert_array_equal(values[:prefix_count], previous[:prefix_count])
    prefix_digest = hashlib.sha256(values[:prefix_count].tobytes()).hexdigest()
    dt = manifest["dt_physics_s"]
    assert dt == 0.001 and len(values) == manifest["sample_count"]
    max_speed = float(np.linalg.norm(values[:, 3:6], axis=1).max())
    params = load_params(ROOT / "configs/quad_params.yaml")
    ground = CompliantGround(manifest["protocol"]["ground"], params.body.mass_kg)
    contact = np.zeros(len(values), dtype=bool)
    near = np.flatnonzero(
        values[:, 2] <= ground.config["height_m"] + np.linalg.norm(ground.pads[0])
    )
    for i in near:
        contact[i] = np.any(ground.contact(QuadState.from_vector(values[i]))[1] > 1e-6)
    acceleration = np.linalg.norm(np.diff(values[:, 3:6], axis=0), axis=1) / dt
    airborne = ~(contact[1:] | contact[:-1])
    max_acceleration = float(acceleration[airborne].max())
    assert max_speed <= 0.25 + 1e-10 and max_acceleration <= 0.5 + 1e-10

    controls = [json.loads(line) for line in (folder / "controls.jsonl").read_text().splitlines()]
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()]
    assert all(row["source"] == "ESTIMATED" for row in controls)
    position_records = [
        json.loads(line) for line in (folder / "backup-position.jsonl").read_text().splitlines()
    ]
    fixes = {round(row["time_s"], 6): row for row in position_records}
    assert len(fixes) == len(position_records)
    for row in position_records:
        assert row["source"] == "SIMULATED_BACKUP_POSITION_FIX"
    rng = np.random.Generator(np.random.PCG64(settings["backup_seed"]))
    errors = {
        round(row["time_s"], 6): rng.normal(0.0, settings["backup_position_std_m"], 3)
        for row in position_records
    }
    estimator_cfg = dict(manifest["estimated_protocol"]["estimator"])
    estimator_cfg.pop("delayed_position_fusion", None)
    shadow = AidedInertialEstimator(estimator_cfg)
    rows = [json.loads(line) for line in (folder / "estimation.jsonl").read_text().splitlines()]
    switches = [event for event in events if event["kind"] == "position_failover"]
    switch_time = switches[0]["time_s"] if switches else None
    assert len(switches) <= 1
    last_agreement = None
    checked_fixes = checked_selected = 0
    for index, row in enumerate(rows):
        t = row["time_s"]
        key = round(t, 6)
        record = fixes.get(key)
        position = None
        if record and not record["dropped"]:
            expected = np.asarray(row["truth_state_audit_only"][:3]) + errors[key]
            np.testing.assert_array_equal(record["position_enu_m"], expected)
            position = PositionFix(t, np.asarray(record["position_enu_m"]))
            checked_fixes += 1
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
            shadow.initialize(packet, stationary_prior=True)
            if index == 0
            else shadow.update(packet)
        )
        if row["navigation_estimate_origin"] == "BACKUP":
            assert switch_time is not None and t >= switch_time - 1e-12
            np.testing.assert_array_equal(row["estimate_state"], estimate.state.as_vector())
            np.testing.assert_array_equal(row["covariance_diagonal"], np.diag(shadow.covariance))
            checked_selected += 1
        else:
            assert row["navigation_estimate_origin"] == "PRIMARY"
            assert switch_time is None or t < switch_time
            primary = np.asarray(row["estimate_state"])
            backup = estimate.state.as_vector()
            last_agreement = {
                "time_s": t,
                "position_difference_m": float(np.linalg.norm(primary[:3] - backup[:3])),
                "velocity_difference_mps": float(np.linalg.norm(primary[3:6] - backup[3:6])),
            }

    report = manifest["position_recovery_report"]
    mission = manifest["observed_navigation"]["mission"]
    continuous = manifest["continuous_audit"]
    assert continuous["interval_count"] == len(values)
    assert continuous["collision_count"] == continuous["clearance_violations"] == 0
    assert continuous["minimum_surface_clearance_lower_bound_m"] >= 0.25
    assert manifest["estimation_metrics"]["estimate_position_max_m"] <= 0.05
    outcome = task["expectation"]
    mission_audit = None
    if switches:
        event = switches[0]
        assert report["primary_status"] == "INVALID" and report["active"] == "BACKUP"
        assert event["last_agreement"] == last_agreement
        assert event["backup_source"] == "SIMULATED_BACKUP_POSITION_FIX"
        assert checked_selected > 0
        assert event["time_s"] - event["backup_position_time_s"] <= 0.05 + 1e-12
        assert event["last_agreement"]["position_difference_m"] <= 0.03
        assert event["last_agreement"]["velocity_difference_mps"] <= 0.05
        assert all(
            row["navigation_estimate_origin"] == "BACKUP"
            for row in controls
            if row["time_s"] >= switch_time
        )
    else:
        assert outcome == "REFUSE_BEFORE_FAILOVER" and report["active"] == "PRIMARY"
        assert report["primary_status"] == report["backup_status"] == "INVALID"

    if outcome == "CERTIFIED_STOP_HOVER_FAILED_MISSION":
        assert mission["state"] == "FAILED" and mission["fault"]["hover_verified_at_s"] is not None
        assert mission["fault"]["reason"] == "PRIMARY_POSITION_TIMEOUT_BACKUP_STOP"
        assert continuous["braking_displacement_m"] <= 0.5
        assert continuous["stop_dwell_completed_at_s"] - mission["fault"]["time_s"] <= 5.0
        assert np.linalg.norm(values[-1, 3:6]) <= 0.02
        mission_audit = audit_mission(path)
        assert mission_audit["status"] == "PASS"
    else:
        rejected = [event for event in events if event["kind"] == "sensor_rejected"]
        assert len(rejected) == 1
        rejected_at = rejected[0]["time_s"]
        assert len(values) == round(rejected_at / dt)
        assert all(row["time_s"] < rejected_at for row in controls)
        assert report["backup_status"] == "INVALID"
        if outcome == "REFUSE_AFTER_FAILOVER":
            assert len(switches) == 1 and rejected_at > switch_time
        else:
            assert not switches

    return {
        "status": "PASS",
        "case_id": task["id"],
        "expectation": outcome,
        "source_manifest": str(path),
        "source_manifest_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "baseline_manifest": str(baseline),
        "prefix_intervals": prefix_count,
        "prefix_state_sha256": prefix_digest,
        "full_state_sha256": manifest["state_sha256"],
        "backup_fixes_reconstructed": checked_fixes,
        "backup_estimates_reconstructed": checked_selected,
        "switch_time_s": switch_time,
        "minimum_clearance_m": continuous["minimum_surface_clearance_lower_bound_m"],
        "maximum_speed_mps": max_speed,
        "maximum_airborne_acceleration_mps2": max_acceleration,
        "stop_displacement_m": continuous.get("braking_displacement_m"),
        "stop_dwell_completed_at_s": continuous.get("stop_dwell_completed_at_s"),
        "final_speed_mps": float(np.linalg.norm(values[-1, 3:6])),
        "mission_audit": mission_audit,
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
