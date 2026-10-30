"""Frozen local three-gyro-bias study with synthetic independent yaw references."""

import argparse
import csv
import json
import traceback
import uuid
import zipfile
from dataclasses import replace
from pathlib import Path

import numpy as np

from core.state import euler_zyx_from_quaternion
from estimation.navigation.filter import wrap
from navigation.benchmark import ROOT
from navigation.heading_calibration_endurance import load_primary_sensors
from navigation.heading_gyro_constraint import identify_gyro, preintegrate_gyro
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest

SPEC = ROOT / "configs/autonomy/heading_gyro_constraint_v1.json"


def reference_from_physical_csv(path, duration, profile, seed, initial_yaw):
    """Explicit synthetic sensor boundary. Only this generator reads physical truth.

    A distinct seeded source, free unknown constant reference offset in the fit.
    This produces hypothetical sensor measurements, not real independent data.
    """
    period, rng = 1 / profile["rate_hz"], np.random.Generator(np.random.PCG64(seed))
    raw = {0.0: initial_yaw}
    with path.open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            t = float(row["sim_time_s"])
            if t > duration + 1e-9:
                break
            if abs(t / period - round(t / period)) <= 1e-8:
                raw[round(t, 9)] = euler_zyx_from_quaternion(
                    np.array([float(row[k]) for k in ("qw", "qx", "qy", "qz")])
                )[2]
    expected = int(np.floor((duration + 1e-9) / period)) + 1
    if len(raw) != expected:
        raise ValueError("Synthetic reference missing actual physical source epochs")
    return {
        t: wrap(yaw + profile["constant_offset_rad"] + float(rng.normal(0, profile["std_rad"])))
        for t, yaw in raw.items()
    }


def transform_samples(samples, duration, end_change, gyro_end):
    beta = np.asarray(gyro_end) / duration
    if end_change == 0 and not np.any(beta):
        return samples
    return tuple(
        replace(
            s,
            delta_angle=tuple(np.asarray(s.delta_angle) + beta * s.interval_s)
            if s.delta_angle is not None
            else None,
            heading=wrap(s.heading + end_change * s.time_s / duration)
            if s.heading is not None and end_change
            else s.heading,
        )
        for s in samples
        if s.time_s <= duration + 1e-9
    )


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    folder = output_root / ("gyro-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "estimation", "navigation", "tools")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += [
        SPEC,
        ROOT / "tests/unit/test_heading_gyro_constraint.py",
        ROOT / "docs/navigation/heading_gyro_constraint_protocol.md",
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
        "real_independent_reference_records": 0,
        "online_control_changes": 0,
        "ready_for_online_use": False,
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    try:
        for task in spec["inputs"]:
            previous = json.loads((ROOT / task["summary"]).read_text(encoding="utf-8"))
            case = next(r for r in previous["results"] if r["id"] == task["case"])
            flight = Path(case["physical_manifest"]).parent
            hashes = {
                name: case["physical_files_sha256"][name]
                for name in ("estimation.jsonl", "samples.csv")
            }
            if any(digest(flight / name) != expected for name, expected in hashes.items()):
                raise ValueError("Retained input changed")
            result["inputs"].append({"id": task["id"], "folder": str(flight), "sha256": hashes})
            save(target, result)
            samples = load_primary_sensors(flight / "estimation.jsonl")
            duration = task["duration_s"]
            if samples[-1].time_s < duration - 1e-9:
                raise ValueError("Incomplete study window")
            references = {}
            for profile in spec["reference_profiles"]:
                if "source_profile" in profile:
                    continue
                if profile["id"] != "none":
                    references[profile["id"]] = reference_from_physical_csv(
                        flight / "samples.csv",
                        duration,
                        profile,
                        task["reference_seeds"][profile["id"]],
                        spec["declared_initial_physical_yaw_rad"],
                    )
                    save(
                        folder / (task["id"] + "-" + profile["id"] + "-synthetic-reference.json"),
                        {
                            "scope": "SYNTHETIC_SENSOR_FROM_PHYSICAL_TRUTH_NOT_REAL_REFERENCE",
                            "profile": profile,
                            "seed": task["reference_seeds"][profile["id"]],
                            "measurements": [
                                {"time_s": t, "heading_rad": h}
                                for t, h in references[profile["id"]].items()
                            ],
                        },
                    )
            for variant in task["variants"]:
                # Preintegration and sensitivities depend on gyro only, not on
                # primary scalar heading changes or a reference. Cache by beta.
                gyro_end = variant["gyro_end_rad"]
                base_samples = transform_samples(samples, duration, 0.0, gyro_end)
                blocks = preintegrate_gyro(base_samples, duration, spec["calibration"])
                for change in variant["primary_end_changes_rad"]:
                    transformed = (
                        blocks
                        if change == 0
                        else [
                            (
                                replace(
                                    b[0],
                                    heading=wrap(b[0].heading + change * b[0].time_s / duration),
                                ),
                                *b[1:],
                            )
                            for b in blocks
                        ]
                    )
                    for profile in spec["reference_profiles"]:
                        source = profile.get("source_profile", profile["id"])
                        reference = references.get(source)
                        cfg = {
                            **spec["calibration"],
                            "reference_std_rad": profile.get("std_rad", 1.0),
                        }
                        if "source_profile" in profile:
                            original = next(
                                p for p in spec["reference_profiles"] if p["id"] == source
                            )
                            cfg["reference_std_rad"] = original["std_rad"]
                        fit = identify_gyro(
                            transformed,
                            cfg,
                            spec["decision"],
                            reference,
                            free_reference_drift=profile.get("free_drift", False),
                        )
                        result["cases"].append(
                            {
                                "input": task["id"],
                                "variant": variant["id"],
                                "reference": profile["id"],
                                "label": "LOCAL_SENSOR_COUNTERFACTUAL_NOT_CLOSED_LOOP_FLIGHT",
                                "audit_only_primary_end_change_rad": change,
                                "audit_only_gyro_end_rad": gyro_end,
                                "identification": fit,
                            }
                        )
                        save(target, result)
                        print(
                            task["id"],
                            variant["id"],
                            change,
                            profile["id"],
                            fit["status"],
                            fit.get("local_std_rad"),
                            flush=True,
                        )
            del samples, base_samples, blocks
        groups = {}
        for row in result["cases"]:
            key = (row["input"], row["variant"], row["audit_only_primary_end_change_rad"])
            groups.setdefault(key, {})[row["reference"]] = row
        comparisons = []
        for key, group in groups.items():
            fine = group["fine"]["identification"]
            none = group["none"]["identification"]
            free = group["fine_free_drift"]["identification"]
            change = key[2]
            correct = (
                fine["status"] == "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
                if change == 0
                else fine["status"] == "LOCAL_LINEAR_DRIFT_EVIDENCE"
                and fine["end_change_rad"] * change > 0
            )
            comparisons.append(
                {
                    "input": key[0],
                    "variant": key[1],
                    "added_primary_change_rad": change,
                    "fine_reference_detection_target_met": bool(correct),
                    "added_reference_information_nondecreasing": fine["information_rad_minus2"]
                    + 1e-6
                    >= none["information_rad_minus2"],
                    "free_reference_drift_information_nonincreasing": free["information_rad_minus2"]
                    <= fine["information_rad_minus2"] + 1e-6,
                }
            )
        result["comparisons"] = comparisons
        result["fine_reference_targets_met"] = all(
            r["fine_reference_detection_target_met"] for r in comparisons
        )
        result["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
        result["inputs_unchanged"] = all(
            digest(Path(r["folder"]) / name) == value
            for r in result["inputs"]
            for name, value in r["sha256"].items()
        )
        passed = (
            len(result["cases"]) == spec["expected_case_count"]
            and result["source_unchanged"]
            and result["inputs_unchanged"]
            and all(
                r["added_reference_information_nondecreasing"]
                and r["free_reference_drift_information_nonincreasing"]
                for r in comparisons
            )
        )
        result["status"] = (
            "GYRO_REFERENCE_LOCAL_STUDY_COMPLETE" if passed else "GYRO_REFERENCE_LOCAL_STUDY_FAIL"
        )
    except Exception as error:
        result["status"], result["error"] = "GYRO_REFERENCE_LOCAL_STUDY_ERROR", repr(error)
        (folder / "exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    save(target, result)
    print(
        result["status"],
        "fine_reference_targets",
        result.get("fine_reference_targets_met"),
        flush=True,
    )
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
