"""Frozen offline sensor counterfactuals; no plant runs or controller changes."""

import argparse
import json
import traceback
import uuid
import zipfile
from dataclasses import replace
from pathlib import Path

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from estimation.navigation.filter import wrap
from navigation.benchmark import ROOT
from navigation.heading_bias_application import BOUND_MODEL, create_estimator
from navigation.heading_calibration_endurance import load_primary_sensors
from navigation.heading_drift import identify_blocks
from navigation.heading_observability_fullrate import preintegrate_blocks
from tools.accept_heading_bias_failure import application, estimator_configuration
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest

SPEC = ROOT / "configs/autonomy/heading_drift_study_v1.json"


def resolve_input(task):
    previous = json.loads((ROOT / task["summary"]).read_text(encoding="utf-8"))
    row = next(r for r in previous["results"] if r["id"] == task["case"])
    trace = Path(row["physical_manifest"]).parent / "estimation.jsonl"
    expected = row["physical_files_sha256"][trace.name]
    if digest(trace) != expected:
        raise ValueError("Retained sensor record changed: " + task["id"])
    return trace, expected, previous.get("certificate")


def load_metadata(path, duration, required, replay):
    epochs, gyros = {}, {}
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            if row["time_s"] > duration + 1e-9:
                break
            if row["heading_fix"] is not None:
                epochs[round(row["time_s"], 9)] = row.get("heading_sensor_epoch")
            if replay:
                gyros[round(row["time_s"], 9)] = tuple(row["imu_gyro"])
    values = set(epochs.values())
    if required and (len(values) != 1 or None in values):
        raise ValueError("Source epoch missing or changed in bound study record")
    return epochs, gyros


def shadow_replay(samples, epochs, gyros, certificate, duration, end_change):
    """Measurement replay only. No dynamics, commands or truth input."""
    app = application(certificate, "offline-drift-shadow")
    app["model"] = BOUND_MODEL
    estimator, _ = create_estimator(estimator_configuration(), app, gravity_mps2=9.80665)
    maximum_nis = 0.0
    count, error = 0, None
    last_time = 0.0
    for sample in samples:
        if sample.time_s > duration + 1e-9:
            break
        t = sample.time_s
        packet = NavigationMeasurements(
            ImuMeasurement(t, np.asarray(gyros[round(t, 9)]), np.asarray(sample.force)),
            PositionFix(t, np.asarray(sample.position)) if sample.position is not None else None,
            HeadingFix(
                t,
                sample.heading
                if end_change == 0
                else wrap(sample.heading + end_change * t / duration),
                sensor_epoch=epochs[round(t, 9)],
            )
            if sample.heading is not None
            else None,
            integrated_dt_s=sample.interval_s,
            delta_velocity_body_mps=sample.delta_velocity,
            delta_angle_body_rad=sample.delta_angle,
        )
        try:
            if count == 0:
                estimator.initialize(packet, stationary_prior=True)
            else:
                estimator.update(packet)
            count += 1
            last_time = t
            innovation = estimator.innovation_records.get("heading")
            if innovation:
                maximum_nis = max(maximum_nis, innovation["nis"])
        except Exception as exception:
            error = repr(exception)
            break
    return {
        "status": estimator.status.value,
        "accepted_packets": count,
        "last_accepted_time_s": last_time,
        "maximum_accepted_heading_nis": maximum_nis,
        "error": error,
        "scope": "SENSOR_REPLAY_ONLY_NO_VEHICLE_OR_COMMANDS",
    }


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    folder = output_root / ("drift-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "estimation", "navigation", "tools")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += [
        SPEC,
        ROOT / "tests/unit/test_heading_drift.py",
        ROOT / "docs/navigation/heading_drift_protocol.md",
        ROOT / "requirements-autonomy.lock.txt",
    ]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    result = {
        "status": "RUNNING",
        "protocol": spec,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "inputs": [],
        "cases": [],
        "new_physical_trials": 0,
        "new_certificates_issued": 0,
        "online_control_changes": 0,
        "ready_for_online_use": False,
    }
    path = folder / "manifest.json"
    save(path, result)
    print(folder, flush=True)
    try:
        for task in spec["inputs"]:
            trace, expected, certificate = resolve_input(task)
            maximum_duration = max(task["windows_s"])
            epochs, gyros = load_metadata(
                trace, maximum_duration, task["epoch_required"], task.get("shadow_replay")
            )
            samples = load_primary_sensors(trace)
            if samples[-1].time_s < maximum_duration - 1e-9:
                raise ValueError("Incomplete retained record")
            blocks = preintegrate_blocks(samples, maximum_duration, spec["calibration"])
            result["inputs"].append(
                {
                    "id": task["id"],
                    "trace": str(trace),
                    "sha256": expected,
                    "epoch_required": task["epoch_required"],
                    "declared_epochs": sorted(str(x) for x in set(epochs.values())),
                }
            )
            save(path, result)
            for duration in task["windows_s"]:
                selected = [b for b in blocks if b[0].time_s <= duration + 1e-9]
                if abs(selected[-1][0].time_s - duration) > 1e-8:
                    raise ValueError("Window lacks endpoint aid")
                for change in spec["counterfactual_end_changes_rad"]:
                    # Only the raw heading value is transformed. IMU preintegration
                    # and covariance blocks do not depend on scalar heading aids.
                    transformed = (
                        selected
                        if change == 0
                        else [
                            (
                                replace(
                                    b[0],
                                    heading=wrap(b[0].heading + change * b[0].time_s / duration),
                                ),
                                *b[1:],
                            )
                            for b in selected
                        ]
                    )
                    fit = identify_blocks(transformed, spec["calibration"], spec["decision"])
                    row = {
                        "input": task["id"],
                        "duration_s": duration,
                        "label": "OFFLINE_COUNTERFACTUAL_SENSOR_TRANSFORM_NOT_A_DRIFT_FLIGHT",
                        "identification": fit,
                        "audit_only_added_end_change_rad": change,
                    }
                    if task.get("shadow_replay"):
                        row["shadow_replay"] = shadow_replay(
                            samples, epochs, gyros, certificate, duration, change
                        )
                    result["cases"].append(row)
                    save(path, result)
                    print(
                        task["id"],
                        duration,
                        change,
                        fit["status"],
                        fit.get("standardized_change"),
                        flush=True,
                    )
        result["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
        result["input_files_unchanged"] = all(
            digest(Path(r["trace"])) == r["sha256"] for r in result["inputs"]
        )
        comparisons = []
        for row in result["cases"]:
            fit, change = row["identification"], row["audit_only_added_end_change_rad"]
            correct = (
                fit["status"] == "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
                if change == 0
                else fit["status"] == "LOCAL_LINEAR_DRIFT_EVIDENCE"
                and fit["end_change_rad"] * change > 0
            )
            comparisons.append(
                {
                    "input": row["input"],
                    "duration_s": row["duration_s"],
                    "added_change_rad": change,
                    "frozen_target_met": bool(correct),
                }
            )
        result["finite_record_detection_checks"] = comparisons
        result["finite_record_detection_targets_met"] = all(
            r["frozen_target_met"] for r in comparisons
        )
        passed = (
            len(result["cases"]) == spec["expected_case_count"]
            and result["source_unchanged"]
            and result["input_files_unchanged"]
        )
        result["status"] = "OFFLINE_DRIFT_STUDY_COMPLETE" if passed else "OFFLINE_DRIFT_STUDY_FAIL"
    except Exception as error:
        result["status"], result["error"] = "OFFLINE_DRIFT_STUDY_ERROR", repr(error)
        (folder / "exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    save(path, result)
    print(
        result["status"],
        "finite_record_targets",
        result.get("finite_record_detection_targets_met"),
        flush=True,
    )
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
