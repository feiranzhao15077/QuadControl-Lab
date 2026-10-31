"""Frozen closed-loop alarm-only shadow observer and independent reference faults."""

import argparse
import concurrent.futures
import csv
import json
import math
import traceback
import uuid
import zipfile
from pathlib import Path

import numpy as np

from core.state import euler_zyx_from_quaternion
from estimation.navigation.filter import wrap
from navigation.benchmark import ROOT
from tools.accept_heading_bias_application import certificates
from tools.accept_heading_bias_failure import records, run_case
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest

SPEC = ROOT / "configs/autonomy/heading_shadow_v1.json"


def audit_reference(folder, config, *, observation_horizon_s=None):
    states = {0.0: 0.0}
    with (folder / "samples.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            t = float(row["sim_time_s"])
            if abs(t / config["period_s"] - round(t / config["period_s"])) < 1e-8:
                states[round(t, 9)] = euler_zyx_from_quaternion(
                    np.array([float(row[k]) for k in ("qw", "qx", "qy", "qz")])
                )[2]
    rng = np.random.Generator(np.random.PCG64(config["seed"]))
    rows = records(folder / "heading-reference.jsonl")
    manifest = json.loads((folder / "manifest.json").read_text())
    last_time = manifest["duration_s"] - manifest["estimated_protocol"]["imu_dt_s"]
    if observation_horizon_s is not None:
        if (
            not math.isfinite(observation_horizon_s)
            or not 0 <= observation_horizon_s <= manifest["duration_s"]
        ):
            raise ValueError("Reference audit horizon must be within planned duration")
        last_time = observation_horizon_s
    expected_count = math.floor((last_time + 1e-9) / config["period_s"]) + 1
    checks = []
    for row in rows:
        t = row["delivery_time_s"]
        noise = float(rng.normal(0.0, config["std_rad"]))
        expected = wrap(
            states[round(t, 9)]
            + config["constant_offset_rad"]
            + config["bias_rate_radps"] * t
            + noise
        )
        fault = config["fault"]
        kind = fault["kind"] if fault and t >= fault["start_s"] - 1e-12 else None
        epoch = "UNEXPECTED_REFERENCE_EPOCH" if kind == "EPOCH_CHANGE" else config["sensor_epoch"]
        checks.append(
            row["heading_rad"] == expected
            and row["noise_audit_only_rad"] == noise
            and row["delivered"] == (kind != "DROPOUT")
            and row["sensor_epoch"] == epoch
            and row["measurement_time_s"] == (t - 0.4 if kind == "STALE" else t)
            and row["model"] == config["model"]
            and row["source"] == "SIMULATED_INDEPENDENT_HEADING_REFERENCE"
        )
    return {
        "passed": len(rows) == expected_count
        and all(checks)
        and all(
            abs(row["delivery_time_s"] - index * config["period_s"]) < 1e-9
            for index, row in enumerate(rows)
        ),
        "reference_samples": len(rows),
        "expected_reference_samples": expected_count,
        "observation_horizon_s": last_time,
        "scope": "RECONSTRUCTED_FROM_COMMITTED_PHYSICAL_CSV_AND_SEPARATE_RNG",
    }


def audit_case(row, task):
    folder = Path(row["physical_manifest"]).parent
    manifest = json.loads(Path(row["physical_manifest"]).read_text())
    checks = {
        "original_physical_and_estimation_gates": row["status"]
        == "PREFIX_PASS_PENDING_REFUSAL_AUDIT",
        "completed_primary_ready": manifest["status"] == "COMPLETED"
        and row["terminal"]["estimator_status"] == "READY",
        "formal_plant_estimated_control_only": manifest["physical_state_authority"]
        == "FORMAL_PYTHON_PLANT"
        and set(manifest["accepted_controller_sources"]) == {"ESTIMATED"},
    }
    if "heading_shadow" in task:
        events = records(folder / "heading-shadow.jsonl")
        report = manifest["heading_shadow_report"]
        expected = task["expected_monitor"]
        checks["expected_terminal_monitor"] = report["status"] == expected
        checks["alarm_only_authority"] = all(
            r["authority"] == "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION" for r in events
        )
        checks["bounded_memory"] = report["maximum_buffered_samples"] <= 4001
        evaluations = [r for r in events if "identification" in r]
        fault = task["heading_shadow"]["sensor"]["fault"]
        if fault:
            unavailable = [r for r in events if r["status"].startswith("UNAVAILABLE")]
            when = task["expected_unavailable_s"]
            checks.update(
                one_prior_no_change_evaluation=len(evaluations) == 1
                and evaluations[0]["time_s"] == 20.0
                and evaluations[0]["status"] == "NO_CHANGE_EVIDENCE",
                invalidated_without_reusing_old_conclusion=len(unavailable) == 1
                and abs(unavailable[0]["time_s"] - when) < 1e-9
                and unavailable[0]["status"] == expected
                and not report["available"]
                and report["latched"],
                no_evaluation_after_latched_fault=report["evaluations"] == 1,
            )
        else:
            checks.update(
                two_causal_windows=[r["time_s"] for r in evaluations] == [20.0, 25.0]
                and [r["window_start_s"] for r in evaluations] == [0.0, 5.0],
                expected_both_windows=all(r["status"] == expected for r in evaluations),
                full_current_reference_windows=all(
                    r["identification"]["reference_samples"] == 101 for r in evaluations
                ),
            )
        row["reference_audit"] = audit_reference(folder, task["heading_shadow"]["sensor"])
        checks["independent_reference_reconstruction"] = row["reference_audit"]["passed"]
        row["monitor_report"], row["monitor_events"] = report, events
    else:
        checks["no_unrequested_monitor"] = "heading_shadow_report" not in manifest
    row["shadow_audit"] = {"passed": all(checks.values()), "checks": checks}
    row["status"] = "CASE_PASS" if all(checks.values()) else "CASE_FAIL"


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    old = json.loads((ROOT / "configs/autonomy/heading_bias_application_v1.json").read_text())
    certificate = certificates(old)["positive"]
    folder = output_root / ("shadow-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / "tests/unit/test_heading_shadow.py",
        ROOT / "docs/navigation/heading_shadow_protocol.md",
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
        "results": [],
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as executor:
        futures = [
            executor.submit(run_case, task, spec, certificate, folder / task["id"])
            for task in spec["tasks"]
        ]
        for future in concurrent.futures.as_completed(futures):
            result["results"].append(future.result())
            save(target, result)
            print(result["results"][-1]["id"], result["results"][-1]["status"], flush=True)
    try:
        rows = {r["id"]: r for r in result["results"]}
        for task in spec["tasks"]:
            audit_case(rows[task["id"]], task)
        pairs = []
        for task in spec["tasks"]:
            if "paired_baseline" not in task:
                continue
            a = Path(rows[task["id"]]["physical_manifest"]).parent
            b = Path(rows[task["paired_baseline"]]["physical_manifest"]).parent
            identical = {
                name: (a / name).read_bytes() == (b / name).read_bytes()
                for name in (
                    "samples.csv",
                    "controls.jsonl",
                    "estimation.jsonl",
                    "heading-perturbation.jsonl",
                )
            }
            pairs.append(
                {
                    "case": task["id"],
                    "baseline": task["paired_baseline"],
                    "files_bit_identical": identical,
                    "passed": all(identical.values()),
                }
            )
        result["paired_no_control_authority_checks"] = pairs
        result["historical_state_identical"] = (
            rows["nominal_baseline"]["physical_audit"]["physical_state_sha256"]
            == spec["historical_state_sha256"]
        )
        for row in rows.values():
            save(folder / row["id"] / "result.json", row)
    except Exception as error:
        result["audit_error"] = repr(error)
        (folder / "audit-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
    result["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
    result["physical_trial_count"] = sum(r["physical_trial_count"] for r in result["results"])
    passed = (
        len(result["results"]) == 9
        and result["physical_trial_count"] == 9
        and result["source_unchanged"]
        and "audit_error" not in result
        and result["historical_state_identical"]
        and all(r["status"] == "CASE_PASS" for r in result["results"])
        and all(r["passed"] for r in result["paired_no_control_authority_checks"])
    )
    result["status"] = (
        "ALARM_ONLY_HEADING_SHADOW_PASS" if passed else "ALARM_ONLY_HEADING_SHADOW_FAIL"
    )
    save(target, result)
    print(result["status"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
