"""One frozen ten-minute run of the declared isolated noncritical-work deployment."""

import argparse
import concurrent.futures
import json
import platform
import sys
import traceback
import uuid
import zipfile
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest
from tools.validate_heading_shadow_gc_isolation import run_arm

SPEC = ROOT / "configs/autonomy/heading_shadow_isolated_endurance_v1.json"


def audit_endurance(
    report, events, spec, *, reference_count, shadow_count, packet_hash, reference_hash
):
    expected_ends = spec["expected_window_ends_s"]
    count = round(spec["duration_s"] / spec["fixture"]["imu_period_s"]) + 1
    accepted = [e for e in events if e.get("event") == "RESULT_ACCEPTED"]
    expired = [e for e in events if e.get("event") == "CONCLUSION_EXPIRED"]
    log = report.get("logging_report", {})
    return {
        "reused_runtime_functional_checks": report.get("functional_checks_passed", False),
        "full_wall_duration_and_packet_count": report.get("packet_count") == count
        and report.get("elapsed_wall_s", 0) >= spec["duration_s"],
        "all_expected_windows_usable_once": sorted(e["metadata"]["window_end_s"] for e in accepted)
        == expected_ends
        and len({e["metadata"]["job_id"] for e in accepted}) == len(expected_ends)
        and all(e["status"] == "NO_CHANGE_EVIDENCE" and e["available"] for e in accepted),
        "every_usable_conclusion_expires": sorted(e["metadata"]["window_end_s"] for e in expired)
        == expected_ends,
        "acknowledged_logs_match_files": log.get("drained", False)
        and log.get("submitted") == log.get("written") == reference_count + shadow_count
        and shadow_count == len(events),
        "reference_cadence_complete": reference_count
        == round(spec["duration_s"] / spec["shadow"]["sensor"]["period_s"]) + 1,
        "raw_packet_bytes_reproduce_retained_input": packet_hash
        == report.get("raw_packet_stream_sha256")
        == spec["expected_packet_sha256"],
        "reference_bytes_reproduce_retained_input": reference_hash
        == spec["expected_reference_sha256"],
    }


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, value in spec["dependencies"].items():
        if digest(ROOT / name) != value:
            raise ValueError("Prerequisite changed: " + name)
    original = Path(spec["retained_input_folder"])
    for name, value in spec["retained_input_sha256"].items():
        if digest(original / name) != value:
            raise ValueError("Retained input changed: " + name)
    folder = output_root / ("isolated-endurance-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for directory in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / directory).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / "tests/unit/test_heading_shadow_isolated_endurance.py",
        ROOT / "tests/unit/test_heading_shadow_log.py",
        ROOT / "tests/unit/test_heading_shadow_gc_pressure.py",
        ROOT / "docs/navigation/heading_shadow_isolated_endurance_protocol.md",
        ROOT / "requirements-autonomy.lock.txt",
    ]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    result = {
        "status": "RUNNING",
        "scope": spec["scope"],
        "protocol": spec,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "python_version": sys.version,
        "numpy_version": np.__version__,
        "platform": platform.platform(),
        "formal_attempt_count": 1,
        "physical_trial_count": 0,
        "hard_realtime_verified": False,
        "global_same_process_gc_fixed": False,
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    try:
        with concurrent.futures.ProcessPoolExecutor(max_workers=1) as executor:
            report = executor.submit(run_arm, spec["arm"], spec, folder / "isolated").result()
        result["report"] = report
        case = folder / "isolated"
        events = [
            json.loads(line) for line in (case / "heading-shadow.jsonl").read_text().splitlines()
        ]
        references = (case / "heading-reference.jsonl").read_text().splitlines()
        result["endurance_checks"] = audit_endurance(
            report,
            events,
            spec,
            reference_count=len(references),
            shadow_count=len(events),
            packet_hash=digest(case / "packets.f64"),
            reference_hash=digest(case / "heading-reference.jsonl"),
        )
        result["finite_latency_target_met"] = report["finite_latency_target_met"]
    except Exception as error:
        result["error"] = repr(error)
        (folder / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
    result["source_unchanged"] = all(digest(ROOT / name) == value for name, value in frozen.items())
    result["retained_input_unchanged"] = all(
        digest(original / name) == value for name, value in spec["retained_input_sha256"].items()
    )
    functional = (
        "error" not in result
        and result["source_unchanged"]
        and result["retained_input_unchanged"]
        and all(result["endurance_checks"].values())
    )
    result["functional_checks_passed"] = functional
    result["status"] = (
        "ISOLATED_SHADOW_ENDURANCE_PASS"
        if functional and result["finite_latency_target_met"]
        else "ISOLATED_SHADOW_ENDURANCE_LATENCY_TARGET_NOT_MET"
        if functional
        else "ISOLATED_SHADOW_ENDURANCE_FAIL"
    )
    result["artifact_sha256"] = {
        p.relative_to(folder).as_posix(): digest(p)
        for p in sorted(folder.rglob("*"))
        if p.is_file() and p != target
    }
    save(target, result)
    print(result["status"], result.get("endurance_checks"), flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
