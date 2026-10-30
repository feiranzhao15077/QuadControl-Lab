"""Frozen process-isolated shadow service with causal result expiry and failures."""

import argparse
import concurrent.futures
import json
import traceback
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from tools.accept_heading_bias_application import certificates
from tools.accept_heading_bias_failure import records, run_case
from tools.accept_heading_calibration_validation import save
from tools.accept_heading_shadow import audit_reference
from tools.design_heading_calibration import digest

SPEC = ROOT / "configs/autonomy/heading_shadow_async_v1.json"


def audit_case(row, task):
    folder = Path(row["physical_manifest"]).parent
    manifest = json.loads(Path(row["physical_manifest"]).read_text())
    checks = {
        "original_physical_and_estimation_gates": row["status"]
        == "PREFIX_PASS_PENDING_REFUSAL_AUDIT",
        "primary_ready_completed": manifest["status"] == "COMPLETED"
        and row["terminal"]["estimator_status"] == "READY",
        "formal_plant_estimated_only": manifest["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
        and set(manifest["accepted_controller_sources"]) == {"ESTIMATED"},
    }
    if "heading_shadow" in task:
        events = records(folder / "heading-shadow.jsonl")
        report = manifest["heading_shadow_report"]
        execution = task["heading_shadow"]["execution"]
        accepted = [r for r in events if r.get("event") == "RESULT_ACCEPTED"]
        checks.update(
            bounded_backlog=report["maximum_pending_jobs"] <= 1
            and report["maximum_inflight_jobs"] <= 1,
            bounded_raw_buffer=report["maximum_buffered_samples"] <= 4001,
            worker_reaped_at_close=report["closed"]
            and report["cleanup"]["worker_reaped"]
            and report["cleanup"]["receiver_reaped"]
            and report["cleanup"]["close_wall_s"] <= 2.0,
            stopped_not_currently_available=not report["available"],
            causal_fresh_result_identity=all(
                r["metadata"]["job_id"] > 0
                and r["metadata"]["generation"] == 0
                and r["metadata"]["window_end_s"] <= r["time_s"] + 1e-9
                and abs(r["metadata"]["window_end_s"] - r["metadata"]["window_start_s"] - 20) < 1e-9
                and 0 <= r["result_age_s"] <= execution["maximum_result_age_s"] + 1e-9
                and r["worker_pid"] == report["owned_worker_pid"]
                and r["worker_pid"] != r["metadata"]["actor_pid"]
                for r in accepted
            ),
            alarm_only_authority=all(
                r["authority"] == "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION" for r in events
            ),
        )
        kind = task["expectation"]
        if kind in {"NORMAL", "DRIFT"}:
            expected = "NO_CHANGE_EVIDENCE" if kind == "NORMAL" else "HEADING_DISAGREEMENT"
            checks["fresh_expected_evidence"] = bool(accepted) and all(
                r["status"] == expected for r in accepted
            )
            checks["old_conclusion_expires"] = any(
                r.get("event") == "CONCLUSION_EXPIRED" for r in events
            )
            checks["no_unexpected_latched_failure"] = not report["latched"]
        elif kind == "LATE_RESULT":
            checks["actual_late_result_discarded"] = (
                not accepted and report["discarded_results"] >= 1
            )
            checks["age_not_rebased_on_arrival"] = any(
                r.get("event") == "RESULT_DISCARDED_AGE" for r in events
            )
        elif kind == "DELAY":
            checks["delayed_worker_never_becomes_current"] = (
                not accepted and report["deadlines_missed"] >= 1
            )
            checks["delayed_worker_backpressure"] = report["maximum_pending_jobs"] == 1
        elif kind == "CRASH":
            checks["worker_crash_isolated"] = (
                not accepted
                and report["latched"]
                and any(r["status"] == "UNAVAILABLE_WORKER_EXIT" for r in events)
            )
        elif kind == "REFERENCE_CHANGE":
            failures = [r for r in events if r["status"] == "UNAVAILABLE_REFERENCE_SOURCE"]
            checks["reference_health_precedes_completion"] = (
                bool(failures) and abs(failures[0]["time_s"] - 22.0) < 1e-9
            )
            checks["no_old_result_resurrects_source"] = (
                all(r["time_s"] < 22.0 for r in accepted) and report["latched"]
            )
        row["reference_audit"] = audit_reference(folder, task["heading_shadow"]["sensor"])
        checks["independent_reference_reconstructed"] = row["reference_audit"]["passed"]
        row["monitor_events"], row["monitor_report"] = events, report
    else:
        checks["unrequested_service_absent"] = "heading_shadow_report" not in manifest
    row["async_audit"] = {"passed": all(checks.values()), "checks": checks}
    row["status"] = "CASE_PASS" if all(checks.values()) else "CASE_FAIL"


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    old = json.loads((ROOT / "configs/autonomy/heading_bias_application_v1.json").read_text())
    certificate = certificates(old)["positive"]
    folder = output_root / ("async-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / "tests/unit/test_heading_shadow_async.py",
        ROOT / "tests/unit/test_heading_shadow.py",
        ROOT / "docs/navigation/heading_shadow_async_protocol.md",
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
        comparisons = []
        for task in spec["tasks"]:
            if "paired_baseline" not in task:
                continue
            a = Path(rows[task["id"]]["physical_manifest"]).parent
            b = Path(rows[task["paired_baseline"]]["physical_manifest"]).parent
            files = {
                name: (a / name).read_bytes() == (b / name).read_bytes()
                for name in (
                    "samples.csv",
                    "controls.jsonl",
                    "estimation.jsonl",
                    "heading-perturbation.jsonl",
                )
            }
            comparisons.append(
                {
                    "case": task["id"],
                    "baseline": task["paired_baseline"],
                    "files_bit_identical": files,
                    "passed": all(files.values()),
                }
            )
        result["paired_no_control_authority_checks"] = comparisons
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
        len(result["results"]) == 8
        and result["physical_trial_count"] == 8
        and result["source_unchanged"]
        and "audit_error" not in result
        and result["historical_state_identical"]
        and all(r["status"] == "CASE_PASS" for r in result["results"])
        and all(r["passed"] for r in result["paired_no_control_authority_checks"])
    )
    result["status"] = "ASYNC_HEADING_SHADOW_PASS" if passed else "ASYNC_HEADING_SHADOW_FAIL"
    save(target, result)
    print(result["status"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
