"""Frozen numeric-only shadow profiles and five single-attempt physical checks."""

import argparse
import concurrent.futures
import json
import traceback
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from navigation.heading_shadow_transport import NUMERIC_ONLY_MODEL
from tools.accept_heading_bias_application import certificates
from tools.accept_heading_bias_failure import run_case
from tools.accept_heading_calibration_validation import save
from tools.accept_heading_shadow_async import audit_case
from tools.design_heading_calibration import digest
from tools.profile_heading_shadow_latency import run as profile

SPEC = ROOT / "configs/autonomy/heading_shadow_allocation_v1.json"


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    folder = output_root / ("allocation-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / ("tests/unit/" + name)
        for name in (
            "test_heading_shadow_transport.py",
            "test_heading_shadow_timing.py",
            "test_heading_shadow_async.py",
            "test_heading_shadow.py",
        )
    ]
    paths += [
        ROOT / "docs/navigation/heading_shadow_allocation_protocol.md",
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
        "profiles": [],
        "results": [],
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    for arm in spec["profile_arms"]:
        path = profile(
            Path(spec["profile_campaign"]),
            folder / "profiles",
            spec["profile_repeats"],
            arm["model"],
            weak_instrumentation=True,
            capture_mode=arm["capture_mode"],
            capture_gc=True,
        )
        result["profiles"].append(
            {
                "arm": arm["id"],
                "manifest": str(path),
                "sha256": digest(path),
                "result": json.loads(path.read_text()),
            }
        )
        save(target, result)
    old = json.loads((ROOT / "configs/autonomy/heading_bias_application_v1.json").read_text())
    certificate = certificates(old)["positive"]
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
            row = rows[task["id"]]
            audit_case(row, task)
            if "heading_shadow" in task:
                report = row["monitor_report"]
                row["numeric_only_storage_check"] = (
                    report["execution_model"] == NUMERIC_ONLY_MODEL
                    and report["numeric_ring_capacity"] == 4001
                    and report["retained_python_sensor_samples"] == 0
                )
                if not row["numeric_only_storage_check"]:
                    row["status"] = "CASE_FAIL"
            save(folder / task["id"] / "result.json", row)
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
        result["no_control_authority_pairs"] = pairs
        profiles = {p["arm"]: p["result"] for p in result["profiles"]}
        primary = profiles["v3_numeric_capture"]
        result["latency_evidence"] = {
            "replay_maxima_ms_by_arm": {
                name: [r["stages"]["complete_callback"]["maximum_ms"] for r in p["runs"]]
                for name, p in profiles.items()
            },
            "physical_callback_maxima_ms": {
                r["id"]: r["monitor_report"]["maximum_stream_callback_wall_s"] * 1000
                for r in result["results"]
                if "monitor_report" in r
            },
        }
        result["finite_latency_targets_met"] = (
            max(r["stages"]["complete_callback"]["maximum_ms"] for r in primary["runs"])
            <= spec["maximum_callback_target_ms"]
            and max(result["latency_evidence"]["physical_callback_maxima_ms"].values())
            <= spec["maximum_callback_target_ms"]
        )
        result["profile_integrity_checks_passed"] = all(
            len(p["result"]["runs"]) == spec["profile_repeats"]
            and p["result"]["status"] == "LATENCY_PROFILE_COMPLETE"
            and all(
                r["worker_busy_confirmed"]
                and not r["gc_capture_overflow"]
                and r["gc_enabled_through_run"]
                and r["gc_thresholds_unchanged"]
                and r["monitor_report"]["cleanup"]["worker_reaped"]
                and r["monitor_report"]["cleanup"]["receiver_reaped"]
                and r["monitor_report"]["maximum_inflight_jobs"] == 1
                and r["monitor_report"]["maximum_pending_jobs"] == 1
                and r["monitor_report"]["numeric_ring_capacity"] == 4001
                and r["monitor_report"]["retained_python_sensor_samples"]
                == (0 if p["result"]["execution_model"] == NUMERIC_ONLY_MODEL else 4001)
                for r in p["result"]["runs"]
            )
            for p in result["profiles"]
        )
        result["historical_state_identical"] = (
            rows["nominal_baseline"]["physical_audit"]["physical_state_sha256"]
            == spec["historical_state_sha256"]
        )
    except Exception as error:
        result["audit_error"] = repr(error)
        (folder / "audit-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
    result["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
    result["physical_trial_count"] = sum(r["physical_trial_count"] for r in result["results"])
    functional = (
        len(result["results"]) == len(spec["tasks"]) == result["physical_trial_count"] == 5
        and result["source_unchanged"]
        and "audit_error" not in result
        and result.get("historical_state_identical", False)
        and result.get("profile_integrity_checks_passed", False)
        and all(r["status"] == "CASE_PASS" for r in result["results"])
        and all(r["passed"] for r in result["no_control_authority_pairs"])
    )
    result["functional_checks_passed"] = functional
    result["status"] = (
        "NUMERIC_ONLY_SHADOW_LATENCY_PASS"
        if functional and result["finite_latency_targets_met"]
        else "NUMERIC_ONLY_SHADOW_LATENCY_TARGET_NOT_MET"
        if functional
        else "NUMERIC_ONLY_SHADOW_LATENCY_FAIL"
    )
    result["hard_realtime_verified"] = False
    save(target, result)
    print(result["status"], result.get("latency_evidence"), flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
