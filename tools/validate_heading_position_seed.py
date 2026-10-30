"""Frozen development regression on every window of the retained stress record."""

import argparse
import concurrent.futures
import json
import math
import time
import uuid
import zipfile
from dataclasses import replace
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT
from navigation.heading_gyro_constraint import identify_gyro, preintegrate_gyro
from navigation.heading_position_seed import identify_seeded
from navigation.heading_shadow_transport import unpack_window
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest

SPEC = ROOT / "configs/autonomy/heading_position_seed_v1.json"
INPUTS = {}


def load_inputs(folder, config):
    global INPUTS
    data = np.memmap(Path(folder) / "packets.f64", dtype="<f8", mode="r").reshape(-1, 19)
    refs = [
        json.loads(line)
        for line in (Path(folder) / "normal-reference.jsonl").read_text().splitlines()
    ]
    INPUTS = {"data": data, "references": refs, "config": config}


def run_window(task):
    config, data = INPUTS["config"], INPUTS["data"]
    end, kind = task["end_s"], task["kind"]
    start, dt = end - config["window_s"], config["imu_period_s"]
    packed = data[round(start / dt) : round(end / dt) + 1, 3:]
    references = np.asarray(
        [
            (r["measurement_time_s"], r["heading_rad"])
            for r in INPUTS["references"]
            if start - 1e-9 <= r["measurement_time_s"] <= end + 1e-9
        ],
        dtype=np.float64,
    )
    samples, refs = unpack_window(packed, references)
    samples = tuple(
        replace(
            s,
            time_s=round(s.time_s - start, 9),
            interval_s=0.0 if i == 0 else s.interval_s,
            delta_velocity=None if i == 0 else s.delta_velocity,
            delta_angle=None if i == 0 else s.delta_angle,
        )
        for i, s in enumerate(samples)
    )
    refs = {round(t - start, 9): yaw for t, yaw in refs}
    rate = task.get("rate_radps", 0.0)
    if kind in {"PRIMARY_DRIFT", "COMMON_DRIFT"}:
        samples = tuple(
            replace(s, heading=s.heading + rate * s.time_s) if s.heading is not None else s
            for s in samples
        )
    if kind in {"REFERENCE_DRIFT", "COMMON_DRIFT"}:
        refs = {t: yaw + rate * t for t, yaw in refs.items()}
    if kind == "GYRO_BIAS":
        beta = np.asarray(task["beta_radps"])
        samples = tuple(
            replace(s, delta_angle=tuple(np.asarray(s.delta_angle) + beta * s.interval_s))
            if s.delta_angle is not None
            else s
            for s in samples
        )
    if kind == "BAD_POSITION":
        samples = tuple(
            replace(s, position=(s.position[0] + (0.5 if i % 20 == 0 else -0.5), *s.position[1:]))
            if s.position is not None
            else s
            for i, s in enumerate(samples)
        )
    started = time.perf_counter()
    blocks = preintegrate_gyro(samples, config["window_s"], config["calibration"])
    old = (
        identify_gyro(blocks, config["calibration"], config["decision"], refs)
        if kind == "NOMINAL"
        else None
    )
    fit = identify_seeded(blocks, config["calibration"], config["decision"], refs)
    expected = task["expected_statuses"]
    return {
        **task,
        "start_s": start,
        "legacy": old,
        "candidate": fit,
        "elapsed_offline_wall_s": time.perf_counter() - started,
        "passed": fit["status"] in expected,
    }


def equivalent(a, b):
    if isinstance(a, dict):
        return (
            isinstance(b, dict) and a.keys() == b.keys() and all(equivalent(a[k], b[k]) for k in a)
        )
    if isinstance(a, list):
        return (
            isinstance(b, list)
            and len(a) == len(b)
            and all(equivalent(x, y) for x, y in zip(a, b, strict=True))
        )
    if type(a) in (float, int) and type(b) in (float, int):
        return math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-10)
    return a == b


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    source = Path(spec["input_folder"])
    for name, expected in spec["input_sha256"].items():
        if digest(source / name) != expected:
            raise ValueError("Frozen input changed: " + name)
    folder = output_root / ("position-seed-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for directory in ("core", "estimation", "navigation", "tools")
        for p in (ROOT / directory).rglob("*.py")
    ]
    paths += [
        SPEC,
        ROOT / "tests/unit/test_heading_position_seed.py",
        ROOT / "tests/unit/test_heading_gyro_constraint.py",
        ROOT / "docs/navigation/heading_position_seed_protocol.md",
        ROOT / "requirements-autonomy.lock.txt",
    ]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    result = {
        "status": "RUNNING",
        "scope": "USED_RECORD_OFFLINE_DEVELOPMENT_NOT_NEW_FLIGHT_OR_LONG_STRESS",
        "protocol": spec,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "physical_trial_count": 0,
        "long_stress_attempt_count": 0,
        "results": [],
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    events = [
        json.loads(line) for line in (source / "normal-shadow.jsonl").read_text().splitlines()
    ]
    old_fits = {
        e["metadata"]["window_end_s"]: e["identification"]
        for e in events
        if e.get("event") == "RESULT_ACCEPTED"
    }
    tasks = [
        {
            "id": "nominal-" + str(end),
            "end_s": end,
            "kind": "NOMINAL",
            "expected_statuses": ["NO_DRIFT_EVIDENCE_IN_THIS_RECORD"],
        }
        for end in spec["window_ends_s"]
    ]
    for end in spec["counterfactual_ends_s"]:
        for kind, expected in (
            ("PRIMARY_DRIFT", ["LOCAL_LINEAR_DRIFT_EVIDENCE"]),
            ("REFERENCE_DRIFT", ["LOCAL_LINEAR_DRIFT_EVIDENCE"]),
            ("COMMON_DRIFT", ["NO_DRIFT_EVIDENCE_IN_THIS_RECORD"]),
            ("GYRO_BIAS", ["NO_DRIFT_EVIDENCE_IN_THIS_RECORD"]),
            (
                "BAD_POSITION",
                [
                    "MODEL_RESIDUAL_REFUSED",
                    "OUTSIDE_LOCAL_ENVELOPE",
                    "UNAVAILABLE_SENSOR_INITIALIZATION",
                ],
            ),
        ):
            tasks.append(
                {
                    "id": kind + "-" + str(end),
                    "end_s": end,
                    "kind": kind,
                    "rate_radps": 0.00015,
                    "beta_radps": [0.00005, -0.00005, 0.0001],
                    "expected_statuses": expected,
                }
            )
    with concurrent.futures.ProcessPoolExecutor(
        max_workers=3, initializer=load_inputs, initargs=(str(source), spec["monitor"])
    ) as executor:
        futures = [executor.submit(run_window, task) for task in tasks]
        for future in concurrent.futures.as_completed(futures):
            row = future.result()
            if row["kind"] == "NOMINAL":
                row["legacy_reproduced"] = equivalent(row["legacy"], old_fits[row["end_s"]])
                row["passed"] = row["passed"] and row["legacy_reproduced"]
            result["results"].append(row)
            save(target, result)
            if len(result["results"]) % 20 == 0:
                print("completed", len(result["results"]), "of", len(tasks), flush=True)
    nominal = [r for r in result["results"] if r["kind"] == "NOMINAL"]
    result["nominal_status_counts"] = {
        label: {
            s: sum(r[label]["status"] == s for r in nominal)
            for s in sorted({r[label]["status"] for r in nominal})
        }
        for label in ("legacy", "candidate")
    }
    result["maximum_candidate_local_correction_rad"] = max(
        r["candidate"].get("local_correction_envelope_rad", 0.0) for r in nominal
    )
    result["maximum_candidate_whitened_residual_rms"] = max(
        r["candidate"].get("whitened_residual_rms", 0.0) for r in nominal
    )
    result["source_unchanged"] = all(digest(ROOT / name) == value for name, value in frozen.items())
    result["inputs_unchanged"] = all(
        digest(source / name) == value for name, value in spec["input_sha256"].items()
    )
    result["status"] = (
        "POSITION_SEED_DEVELOPMENT_PASS"
        if (
            result["source_unchanged"]
            and result["inputs_unchanged"]
            and set(old_fits) == set(spec["window_ends_s"])
            and len(result["results"]) == len(tasks) == 124
            and all(r["passed"] for r in result["results"])
        )
        else "POSITION_SEED_DEVELOPMENT_FAIL"
    )
    save(target, result)
    print(result["status"], result["nominal_status_counts"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
