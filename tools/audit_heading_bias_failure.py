"""Repair only the manifest-schema audit error; never launch a physical trial."""

import argparse
import json
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from tools.accept_heading_bias_failure import refusal_audit
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest

RUNNER = "tools/accept_heading_bias_failure.py"


def audit(path):
    folder = path.parent
    original = folder / "manifest-before-audit-repair.json"
    result = json.loads(original.read_text())
    evidence = json.loads((folder / "audit-error.json").read_text())
    if not evidence["all_frozen_sources_unchanged_before_repair"]:
        raise ValueError("Frozen source changed before audit repair")
    if digest(folder / "source.zip") != result["source_archive_sha256"]:
        raise ValueError("Frozen source archive changed")
    changes = {
        name: {"frozen": expected, "current": digest(ROOT / name)}
        for name, expected in result["source_sha256"].items()
        if digest(ROOT / name) != expected
    }
    if set(changes) != {RUNNER}:
        raise ValueError("Unexpected source delta in audit-only repair")
    with zipfile.ZipFile(folder / "source.zip") as archive:
        before = archive.read(RUNNER)
    after = before.replace(
        b'config = manifest["mission_protocol"]', b'config = manifest["estimated_protocol"]'
    )
    if before == after or (ROOT / RUNNER).read_bytes() != after:
        raise ValueError("Runner change exceeds the single audit schema lookup")
    rows = {r["id"]: r for r in result["results"]}
    nominal = rows["nominal"]
    if nominal["physical_audit"]["failures"] or not nominal["covariance_audit"]["passed"]:
        raise ValueError("Normal comparison failed its frozen gates")
    if nominal["terminal"]["estimator_status"] != "READY":
        raise ValueError("Normal comparison did not finish READY")
    if nominal["physical_audit"]["maximum_attitude_estimation_rms_deg"] > 0.08:
        raise ValueError("Normal comparison exceeds frozen attitude gate")
    for task in result["protocol"]["tasks"]:
        row = rows[task["id"]]
        flight = Path(row["physical_manifest"]).parent
        if any(
            digest(flight / name) != expected
            for name, expected in row["physical_files_sha256"].items()
        ):
            raise ValueError("Raw physical evidence changed: " + task["id"])
        expected_failures = ["runner_status"] if "change_s" in task else []
        passed = (
            row["physical_audit"]["failures"] == expected_failures
            and row["covariance_audit"]["passed"]
            and row["independent_numeric_cutoff"] is None
        )
        if "change_s" in task:
            row["refusal_audit"] = refusal_audit(
                flight,
                json.loads(Path(row["physical_manifest"]).read_text()),
                task,
                Path(nominal["physical_manifest"]).parent,
            )
            passed = passed and row["refusal_audit"]["passed"]
        row["status"] = "CASE_PASS" if passed else "CASE_FAIL"
    result.update(
        source_unchanged=False,
        source_unchanged_through_all_physical_trials=True,
        physical_raw_files_unchanged=True,
        source_changes=changes,
        physical_trial_count=sum(r["physical_trial_count"] for r in rows.values()),
        audit_repair={
            "reason": "KeyError: mission_protocol after all three physical trials",
            "change": "Read estimated_protocol, the actual current benchmark manifest field",
            "scope": "ONE_POST_PHYSICAL_AUDIT_LOOKUP_ONLY; gates and physics unchanged",
            "original_manifest_sha256": digest(original),
            "error_record_sha256": digest(folder / "audit-error.json"),
            "auditor_sha256": digest(ROOT / "tools/audit_heading_bias_failure.py"),
            "physical_retries": 0,
        },
    )
    passed = (
        len(rows) == 3
        and result["physical_trial_count"] == 3
        and all(r["passed"] for r in result["preflight"])
        and all(r["status"] == "CASE_PASS" for r in rows.values())
    )
    result["status"] = (
        "PRIOR_HEADING_FAILURE_PASS_WITH_AUDIT_REPAIR"
        if passed
        else "PRIOR_HEADING_FAILURE_FAIL_WITH_AUDIT_REPAIR"
    )
    save(path, result)
    print(result["status"])
    for row in rows.values():
        print(row["id"], row["status"], row.get("refusal_audit", {}))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    audit(parser.parse_args().manifest)
