"""Reconstruct shared heading errors and verify landing or common-heading refusal."""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from core.state import euler_zyx_from_quaternion
from estimation.navigation.delayed import navigation_estimator
from estimation.navigation.filter import NavigationEstimateRejected
from estimation.navigation.recovery import BackupPositionEstimator
from navigation.heading_development import configuration, specification_path
from tools.audit_position_recovery import read_samples
from tools.audit_recovery_landing import verify_independent_clearance
from tools.audit_recovery_revision import audit as recovery_audit


def records(path):
    return [json.loads(s) for s in path.read_text().splitlines()]


def verify_heading(m, folder, values, estimates):
    config = m["mission_protocol"]["heading_perturbation"]
    assert m["estimated_protocol"]["heading_perturbation"] == config
    assert m["estimated_protocol"]["estimator"]["heading_fix_std_rad"] == 0.002
    assert m["estimated_protocol"]["estimator"]["heading_nis_limit"] == 10.83
    rng = np.random.Generator(np.random.PCG64(config["seed"]))
    fixes = records(folder / "heading-perturbation.jsonl")
    by_time = {}
    for i, row in enumerate(fixes):
        t = row["time_s"]
        assert abs(t - i * m["estimated_protocol"]["aiding_dt_s"]) < 1e-10
        index = round(t / m["dt_physics_s"]) - 1
        true_heading = 0.0 if index < 0 else euler_zyx_from_quaternion(values[index, 6:10])[2]
        assert true_heading == row["ideal_heading_audit_only_rad"]
        active = t >= config["start_s"] - 1e-12
        noise = (
            float(rng.standard_normal() * config["std_rad"])
            if active and config["std_rad"]
            else 0.0
        )
        bias = config["bias_rad"] if active else 0.0
        angle = true_heading + noise + bias
        measured = (
            math.atan2(math.sin(angle), math.cos(angle))
            if noise != 0 or bias != 0
            else true_heading
        )
        assert row["noise_rad"] == noise and row["applied_bias_rad"] == bias
        assert row["active"] == active and row["heading_fix_rad"] == measured
        assert row["source"] == "SIMULATED_HEADING_FIX"
        by_time[round(t, 6)] = row
    errors = []
    for row in estimates:
        t = row["time_s"]
        key = round(t, 6)
        if row["heading_fix"] is not None:
            assert row["heading_fix"] == by_time[key]["heading_fix_rad"]
        truth = np.array(row["truth_state_audit_only"])
        if t > 0:
            np.testing.assert_array_equal(truth, values[round(t / m["dt_physics_s"]) - 1])
        estimated = np.array(row["estimate_state"])
        errors.append(
            [
                np.linalg.norm(estimated[:3] - truth[:3]),
                np.linalg.norm(estimated[3:6] - truth[3:6]),
                math.degrees(
                    2 * math.acos(min(1.0, abs(float(np.dot(estimated[6:10], truth[6:10])))))
                ),
                np.linalg.norm(estimated[10:13] - truth[10:13]),
            ]
        )
    errors = np.array(errors)
    report = {
        "estimate_position_max_m": float(errors[:, 0].max()),
        "estimate_position_rms_m": float(np.sqrt(np.mean(errors[:, 0] ** 2))),
        "estimate_velocity_max_mps": float(errors[:, 1].max()),
        "estimate_velocity_rms_mps": float(np.sqrt(np.mean(errors[:, 1] ** 2))),
        "estimate_attitude_max_deg": float(errors[:, 2].max()),
        "estimate_attitude_rms_deg": float(np.sqrt(np.mean(errors[:, 2] ** 2))),
        "estimate_angular_velocity_max_radps": float(errors[:, 3].max()),
    }
    for key, value in report.items():
        assert abs(value - m["estimation_metrics"][key]) < 1e-10
        assert value <= m["estimated_protocol"]["gates"][key] + 1e-12
    return by_time, report


def verify_common_rejection(m, folder, estimates, fixes, when):
    config = m["estimated_protocol"]["estimator"]
    primary = navigation_estimator(config)
    backup_config = dict(config)
    backup_config.pop("delayed_position_fusion", None)
    backup = BackupPositionEstimator(backup_config)
    backup_rows = {round(r["time_s"], 6): r for r in records(folder / "backup-position.jsonl")}

    def shadow(packet):
        row = backup_rows.get(round(packet.imu.time_s, 6))
        fix = PositionFix(packet.imu.time_s, row["position_enu_m"], row["source"]) if row else None
        from dataclasses import replace

        return replace(packet, position=fix)

    for i, row in enumerate(estimates):
        t = row["time_s"]
        position = (
            PositionFix(row["position_fix_time_s"], row["position_fix"])
            if row["position_fix"] is not None
            else None
        )
        heading = HeadingFix(t, row["heading_fix"]) if row["heading_fix"] is not None else None
        packet = NavigationMeasurements(
            ImuMeasurement(t, row["imu_gyro"], row["imu_specific_force"]),
            position,
            heading,
            row["integrated_interval_s"],
            row["delta_velocity_body_mps"],
            row["delta_angle_body_rad"],
        )
        if i == 0:
            result = primary.initialize(packet, stationary_prior=True)
            backup.initialize(shadow(packet), stationary_prior=True)
        else:
            result = primary.update(packet)
            backup.update(shadow(packet))
        np.testing.assert_array_equal(result.state.as_vector(), row["estimate_state"])
    final = next(
        r for r in records(folder / "measurement-noise.jsonl") if abs(r["time_s"] - when) < 1e-12
    )
    q = final["packet"]
    packet = NavigationMeasurements(
        ImuMeasurement(when, q["gyro"], q["force"]),
        PositionFix(when, q["position"]),
        HeadingFix(when, fixes[round(when, 6)]["heading_fix_rad"]),
        final["integrated_dt_s"],
        q["delta_velocity"],
        q["delta_angle"],
    )
    nis = []
    for estimator, measurement in [(primary, packet), (backup, shadow(packet))]:
        try:
            estimator.update(measurement)
        except NavigationEstimateRejected:
            pass
        else:
            raise AssertionError("Common corrupt heading must reject in both filters")
        innovation = estimator.innovation_records["heading"]
        assert not innovation["accepted"] and innovation["nis"] > 10.83
        nis.append(innovation["nis"])
    return nis


def audit(path, baseline_root):
    path = Path(path)
    m = json.loads(path.read_text())
    spec, task, expected, _, _ = configuration(
        m["mission_protocol"]["heading_development_task"]["id"]
    )
    assert m["mission_protocol"] == expected and m["status"] == "FAILED"
    folder = path.parent
    values = read_samples(folder / "samples.csv")
    estimates = records(folder / "estimation.jsonl")
    fixes, estimation = verify_heading(m, folder, values, estimates)
    baseline = json.loads((Path(baseline_root) / "manifest.json").read_text())
    old = next(r for r in baseline["results"] if r["case_id"] == task["base_case_id"])
    baseline_manifest = json.loads(Path(old["flight_manifest"]).read_text())
    if task["expectation"] == "HEADING_INNOVATION_REFUSAL":
        when = m["mission_protocol"]["heading_perturbation"]["start_s"]
        rejected = [e for e in records(folder / "events.jsonl") if e["kind"] == "sensor_rejected"]
        assert len(rejected) == 1 and rejected[0]["time_s"] == when
        assert len(values) == round(when / m["dt_physics_s"])
        assert all(r["time_s"] < when for r in records(folder / "controls.jsonl"))
        assert not any(e["kind"] == "position_failover" for e in records(folder / "events.jsonl"))
        report = m["position_recovery_report"]
        assert (
            report["active"] == "PRIMARY"
            and report["primary_status"] == report["backup_status"] == "INVALID"
        )
        assert not m["completed_landing"]
        assert set(m["accepted_controller_sources"]) == {"ESTIMATED"}
        assert m["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
        previous = read_samples(Path(old["flight_manifest"]).parent / "samples.csv")
        assert np.array_equal(values, previous[: len(values)])
        result = {
            "status": "PASS",
            "case_id": task["id"],
            "expectation": task["expectation"],
            "physical_landing": False,
            "final_time_s": when,
            "full_state_sha256": m["state_sha256"],
            "primary_backup_rejected_heading_nis": verify_common_rejection(
                m, folder, estimates, fixes, when
            ),
            "independent_minimum_clearance_m": verify_independent_clearance(values, m, folder),
            "compared_legacy_prefix_intervals": len(values),
        }
    else:
        result = recovery_audit(path, configure=configuration, protocol_path=specification_path)
        if task["profile"] == "zero":
            assert m["state_sha256"] == baseline_manifest["state_sha256"]
            assert np.array_equal(
                values, read_samples(Path(old["flight_manifest"]).parent / "samples.csv")
            )
            result["complete_legacy_state_identical"] = True
    result.update(
        heading_fixes_reconstructed=len(fixes),
        independent_estimation_metrics=estimation,
        scope=spec["scope"],
        heading_profile=task["profile"],
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--baseline-root", type=Path, required=True)
    args = parser.parse_args()
    result = audit(args.manifest, args.baseline_root)
    with args.output.open("x", encoding="utf-8") as f:
        json.dump(result, f, indent=2)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
