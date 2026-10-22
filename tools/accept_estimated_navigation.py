"""Save the Phase 3 specific-force diagnostic, expected fault rejections and repeat evidence."""

from __future__ import annotations

import csv
import hashlib
import json
import uuid

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from estimation.attitude import MinimalAttitudeEstimator
from estimation.navigation import AidedInertialEstimator, NavigationEstimateRejected
from navigation.benchmark import ROOT, run_scenario
from visualization.journal import source_snapshot

PROTOCOL = ROOT / "configs/autonomy/phase3_estimated_navigation.json"


def dynamic_diagnostic(protocol, output):
    scenario = protocol["dynamic_diagnostic"]
    acceleration = np.array(scenario["acceleration_mps2"], dtype=float)
    initial = np.array([0.0, 0.0, 1.0])
    gravity = np.array([0.0, 0.0, 9.80665])
    aided = AidedInertialEstimator(protocol["estimator"])
    legacy = MinimalAttitudeEstimator()
    maximum_aided = maximum_legacy = 0.0
    aiding_stride = round(protocol["aiding_dt_s"] / protocol["imu_dt_s"])
    with (output / "specific-force-diagnostic.csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "time_s",
                "aided_error_deg",
                "legacy_error_deg",
                "position_error_m",
                "velocity_error_mps",
            ]
        )
        for index in range(round(scenario["duration_s"] / protocol["imu_dt_s"]) + 1):
            t = index * protocol["imu_dt_s"]
            position = initial + 0.5 * acceleration * t * t
            imu = ImuMeasurement(t, np.zeros(3), gravity + (acceleration if index else 0))
            packet = NavigationMeasurements(
                imu,
                PositionFix(t, position) if index % aiding_stride == 0 else None,
                HeadingFix(t, 0.0) if index % aiding_stride == 0 else None,
                integrated_dt_s=protocol["imu_dt_s"] if index else 0.0,
                delta_velocity_body_mps=imu.specific_force_body_mps2 * protocol["imu_dt_s"]
                if index
                else None,
                delta_angle_body_rad=np.zeros(3) if index else None,
            )
            if index == 0:
                estimated = aided.initialize(packet, stationary_prior=True)
                old = legacy.initialize(imu)
            else:
                estimated = aided.update(packet)
                old = legacy.update(imu)
            # True orientation is identity for this analytic externally accelerated body.
            aided_error = float(np.rad2deg(2 * np.arccos(min(1.0, abs(estimated.attitude[0])))))
            legacy_error = float(np.rad2deg(2 * np.arccos(min(1.0, abs(old.attitude[0])))))
            maximum_aided, maximum_legacy = (
                max(maximum_aided, aided_error),
                max(maximum_legacy, legacy_error),
            )
            writer.writerow(
                [
                    t,
                    aided_error,
                    legacy_error,
                    np.linalg.norm(estimated.state.position_world_m - position),
                    np.linalg.norm(estimated.state.velocity_world_mps - acceleration * t),
                ]
            )
    assert maximum_aided <= scenario["maximum_aided_attitude_error_deg"]
    assert maximum_legacy >= scenario["minimum_legacy_attitude_error_deg"]
    return {
        "aided_attitude_max_deg": maximum_aided,
        "legacy_attitude_max_deg": maximum_legacy,
        "scope": scenario["scope"],
    }


def fault_case(name, protocol, output):
    root = output / "faults" / name
    try:
        run_scenario(
            protocol["faults"]["scenario"],
            output_root=root,
            estimated=True,
            fault=name,
            duration_override=protocol["faults"]["duration_s"],
        )
    except NavigationEstimateRejected as error:
        rejection = str(error)
    else:
        raise AssertionError("Injected invalid input was not rejected: " + name)
    manifest_path = next(root.glob("*/manifest.json"))
    manifest = json.loads(manifest_path.read_text())
    events = [
        json.loads(line)
        for line in (manifest_path.parent / "events.jsonl").read_text().splitlines()
    ]
    event = events[-1]
    assert event["kind"] in ("sensor_rejected", "observation_rejected")
    assert (
        protocol["faults"]["injection_time_s"]
        <= event["time_s"]
        <= protocol["faults"]["latest_rejection_time_s"]
    )
    assert manifest["status"] == "FAILED" and manifest["sample_count"] == event["step_index"]
    controls = [
        json.loads(line)
        for line in (manifest_path.parent / "controls.jsonl").read_text().splitlines()
    ]
    assert all(row["source"] == "ESTIMATED" and row["time_s"] < event["time_s"] for row in controls)
    assert manifest["accepted_controller_sources"] == {"ESTIMATED": len(controls)}
    return {
        "fault": name,
        "expected_rejection": "PASS",
        "time_s": event["time_s"],
        "reason": rejection,
        "manifest": str(manifest_path),
        "no_next_plant_commit": True,
        "accepted_sources": manifest["accepted_controller_sources"],
    }


def main():
    protocol = json.loads(PROTOCOL.read_text())
    output = ROOT / "results/autonomy/phase3" / ("validation-" + uuid.uuid4().hex)
    output.mkdir(parents=True, exist_ok=False)
    print(json.dumps({"evidence": str(output)}), flush=True)
    report = {
        "status": "RUNNING",
        "protocol_sha256": hashlib.sha256(PROTOCOL.read_bytes()).hexdigest(),
        "source": source_snapshot(ROOT, output / "source.zip"),
    }
    try:
        report["specific_force"] = dynamic_diagnostic(protocol, output)
        print(json.dumps(report["specific_force"]), flush=True)
        report["faults"] = [
            fault_case(name, protocol, output) for name in protocol["faults"]["cases"]
        ]
        repeats = [
            run_scenario(
                "hover_offset",
                estimated=True,
                output_root=output / "repeats",
                duration_override=2.0,
            )
            for _ in range(2)
        ]
        assert repeats[0]["state_sha256"] == repeats[1]["state_sha256"]
        report["repeat"] = {
            "bit_identical": True,
            "state_sha256": repeats[0]["state_sha256"],
            "manifests": [row["manifest"] for row in repeats],
        }
        baseline = run_scenario(
            "hover_offset", output_root=output / "truth-regression", duration_override=2.0
        )
        assert (
            baseline["state_sha256"]
            == "fe7fcc1ed47104351288b7b147fd21634d793701eeb4f414ef04d8e979bdee06"
        )
        report["phase2_truth_regression"] = {
            "bit_identical": True,
            "manifest": baseline["manifest"],
        }
        report["status"] = "PASS"
    except BaseException as error:
        report.update(status="FAIL", reason=repr(error))
        raise
    finally:
        (output / "manifest.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "source"}), flush=True)


if __name__ == "__main__":
    main()
