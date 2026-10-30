"""Retained-record development checks, explicitly not a new physical holdout."""

import argparse
import concurrent.futures
import copy
import json
import uuid
import zipfile
from dataclasses import replace
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT
from navigation.heading_calibration_endurance import load_primary_sensors
from navigation.heading_gyro_constraint import preintegrate_gyro
from navigation.heading_position_gls_seed import identify_correlated_seeded
from navigation.heading_position_seed import identify_seeded
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest

SPEC = ROOT / "configs/autonomy/heading_position_gls_development_v1.json"


def execute(task, config):
    folder = Path(task["physical_folder"])
    samples = tuple(
        s
        for s in load_primary_sensors(folder / "estimation.jsonl")
        if task["start_s"] - 1e-9 <= s.time_s <= task["end_s"] + 1e-9
    )
    samples = tuple(
        replace(
            s,
            time_s=round(s.time_s - task["start_s"], 9),
            interval_s=0.0 if i == 0 else s.interval_s,
            delta_velocity=None if i == 0 else s.delta_velocity,
            delta_angle=None if i == 0 else s.delta_angle,
        )
        for i, s in enumerate(samples)
    )
    refs = {
        round(r["measurement_time_s"] - task["start_s"], 9): r["heading_rad"]
        for r in (
            json.loads(line)
            for line in (folder / "heading-reference.jsonl").read_text().splitlines()
        )
        if r["delivered"]
        and task["start_s"] - 1e-9 <= r["measurement_time_s"] <= task["end_s"] + 1e-9
    }
    variant = task.get("variant", "ORIGINAL")
    rate = 0.00015
    if variant in ("PRIMARY_DRIFT", "COMMON_DRIFT"):
        samples = tuple(
            replace(s, heading=s.heading + rate * s.time_s) if s.heading is not None else s
            for s in samples
        )
    if variant in ("REFERENCE_DRIFT", "COMMON_DRIFT"):
        refs = {t: v + rate * t for t, v in refs.items()}
    if variant == "GYRO_BIAS":
        samples = tuple(
            replace(
                s,
                delta_angle=tuple(
                    np.asarray(s.delta_angle) + np.array([5e-5, -4e-5, 8e-5]) * s.interval_s
                ),
            )
            if s.delta_angle is not None
            else s
            for s in samples
        )
    if variant == "BAD_POSITION":
        samples = tuple(
            replace(
                s,
                position=(
                    s.position[0] + (0.15 if round(s.time_s / 0.05) % 2 else -0.15),
                    *s.position[1:],
                ),
            )
            if s.position is not None
            else s
            for s in samples
        )
    blocks = preintegrate_gyro(samples, 20.0, config["calibration"])
    old = (
        identify_seeded(blocks, config["calibration"], config["decision"], refs)
        if variant == "ORIGINAL"
        else None
    )
    fit = identify_correlated_seeded(blocks, config["calibration"], config["decision"], refs)
    checks = {"expected_candidate_status": fit["status"] in task["expected_statuses"]}
    if old is not None:
        checks["legacy_status_reproduced"] = old["status"] == task["legacy_status"]
        if task.get("legacy_correction_rad") is not None:
            checks["legacy_correction_reproduced"] = (
                abs(old["local_correction_envelope_rad"] - task["legacy_correction_rad"]) <= 1e-9
            )
    if fit["status"] in ("NO_DRIFT_EVIDENCE_IN_THIS_RECORD", "LOCAL_LINEAR_DRIFT_EVIDENCE"):
        checks["final_limits_unchanged"] = (
            fit["local_correction_envelope_rad"] <= 0.02 and fit["whitened_residual_rms"] <= 2
        )
    return {
        **task,
        "legacy": old,
        "candidate": fit,
        "checks": checks,
        "passed": all(checks.values()),
    }


def run(output_root):
    config = json.loads(SPEC.read_text())
    for name, h in config["dependencies"].items():
        if digest(ROOT / name) != h:
            raise ValueError("Prerequisite changed: " + name)
    retained = Path(config["retained_manifest"])
    if digest(retained) != config["retained_manifest_sha256"]:
        raise ValueError("Retained failed campaign changed")
    original = json.loads(retained.read_text())
    tasks = []
    input_hashes = {}
    for row in original["results"]:
        if "monitor_events" not in row:
            continue
        folder = Path(row["physical_manifest"]).parent
        for name in ("estimation.jsonl", "heading-reference.jsonl"):
            h = digest(folder / name)
            if h != row["physical_files_sha256"][name]:
                raise ValueError("Retained input changed")
            input_hashes[str(folder / name)] = h
        for event in row["monitor_events"]:
            if event.get("event") != "RESULT_ACCEPTED":
                continue
            fit = event["identification"]
            end = event["metadata"]["window_end_s"]
            expected = (
                "UNAVAILABLE_SENSOR_INITIALIZATION"
                if "hover" in row["id"]
                else "LOCAL_LINEAR_DRIFT_EVIDENCE"
                if "drift" in row["id"] or "reference_dropout" in row["id"]
                else "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
            )
            t = {
                "id": row["id"] + "_" + str(end),
                "physical_folder": str(folder),
                "start_s": end - 20,
                "end_s": end,
                "legacy_status": fit["status"],
                "legacy_correction_rad": fit.get("local_correction_envelope_rad"),
                "expected_statuses": [expected],
            }
            tasks.append(t)
            if row["id"] in config["counterfactual_records"] and end == 20:
                for variant, expected_statuses in config["counterfactuals"].items():
                    v = copy.deepcopy(t)
                    v.update(
                        id=t["id"] + "_" + variant,
                        variant=variant,
                        expected_statuses=expected_statuses,
                    )
                    tasks.append(v)
    folder = output_root / ("gls-seed-development-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for d in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / d).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / n
        for n in (
            "tests/unit/test_heading_position_gls_seed.py",
            "docs/navigation/heading_position_gls_protocol.md",
            "requirements-autonomy.lock.txt",
        )
    ]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    result = {
        "status": "RUNNING",
        "scope": "RETAINED_DATA_DEVELOPMENT_NOT_FRESH_HOLDOUT",
        "protocol": config,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "input_sha256": input_hashes,
        "physical_attempts": 0,
        "results": [],
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as executor:
        futures = {executor.submit(execute, t, config): t for t in tasks}
        for f in concurrent.futures.as_completed(futures):
            try:
                row = f.result()
            except Exception as error:
                row = {**futures[f], "passed": False, "error": repr(error)}
            result["results"].append(row)
            save(target, result)
            print(row["id"], row["passed"], flush=True)
    result["source_unchanged"] = all(digest(ROOT / n) == v for n, v in frozen.items())
    result["inputs_unchanged"] = all(digest(Path(n)) == v for n, v in input_hashes.items())
    result["status"] = (
        "CORRELATED_POSITION_SEED_DEVELOPMENT_PASS"
        if len(result["results"]) == config["expected_windows"]
        and all(r["passed"] for r in result["results"])
        and result["source_unchanged"]
        and result["inputs_unchanged"]
        else "CORRELATED_POSITION_SEED_DEVELOPMENT_FAIL"
    )
    save(target, result)
    print(result["status"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
