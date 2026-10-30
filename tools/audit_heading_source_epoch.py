"""Offline repair of metadata comparison, preserving every other raw byte."""

import argparse
import json
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import digest

RUNNER = "tools/accept_heading_source_epoch.py"
OLD_COMPARISON = """        stripped = []
        for row in records(bound / "estimation.jsonl"):
            row.pop("heading_sensor_epoch")
            stripped.append(json.dumps(row) + "\\n")
        comparison["estimate_trace_after_removing_metadata"] = (
            "".join(stripped).encode() == (baseline / "estimation.jsonl").read_bytes()
        )
"""
NEW_COMPARISON = """        comparison["estimate_trace_after_removing_metadata"] = (
            without_epoch_metadata((bound / "estimation.jsonl").read_bytes())
            == (baseline / "estimation.jsonl").read_bytes()
        )
"""


def without_epoch_metadata(data):
    """Delete exactly one emitted metadata field per row, leaving other bytes alone."""
    result = []
    for line in data.splitlines(keepends=True):
        row = json.loads(line)
        token = (
            '"heading_sensor_epoch": ' + json.dumps(row["heading_sensor_epoch"]) + ", "
        ).encode()
        if line.count(token) != 1:
            raise ValueError("Expected one middle-position epoch metadata field per emitted row")
        result.append(line.replace(token, b"", 1))
    return b"".join(result)


def audit(path):
    folder = path.parent
    original = folder / "manifest-original-failed.json"
    result = json.loads(original.read_text())
    if result["status"] != "HEADING_EPOCH_BINDING_FAIL" or not result["source_unchanged"]:
        raise ValueError("Expected retained original failed frozen result")
    comparisons = result["comparisons"]
    if comparisons["estimate_trace_after_removing_metadata"] is not False or not all(
        value
        for key, value in comparisons.items()
        if key != "estimate_trace_after_removing_metadata"
    ):
        raise ValueError("Repair cannot waive other original failed comparisons")
    if digest(folder / "source.zip") != result["source_archive_sha256"]:
        raise ValueError("Frozen source archive changed")
    changes = {
        name: {"frozen": expected, "current": digest(ROOT / name)}
        for name, expected in result["source_sha256"].items()
        if digest(ROOT / name) != expected
    }
    if set(changes) != {RUNNER}:
        raise ValueError("Unexpected frozen source changes")
    with zipfile.ZipFile(folder / "source.zip") as archive:
        before = archive.read(RUNNER).decode().replace("\r\n", "\n")
    expected = before.replace(
        "from tools.design_heading_calibration import digest\n",
        "from tools.audit_heading_source_epoch import without_epoch_metadata\n"
        "from tools.design_heading_calibration import digest\n",
    ).replace(OLD_COMPARISON, NEW_COMPARISON)
    if expected == before or (ROOT / RUNNER).read_text() != expected:
        raise ValueError("Runner change exceeds the audit-only byte-comparison repair")
    rows = {r["id"]: r for r in result["results"]}
    for row in rows.values():
        if row["status"] != "CASE_PASS" or not row["epoch_audit"]["passed"]:
            raise ValueError("An original case failed its frozen behavioral gates")
        flight = Path(row["physical_manifest"]).parent
        if any(
            digest(flight / name) != value for name, value in row["physical_files_sha256"].items()
        ):
            raise ValueError("Original physical evidence changed")
    a = (Path(rows["legacy_nominal"]["physical_manifest"]).parent / "estimation.jsonl").read_bytes()
    b = (Path(rows["bound_nominal"]["physical_manifest"]).parent / "estimation.jsonl").read_bytes()
    comparisons["estimate_trace_after_removing_metadata"] = without_epoch_metadata(b) == a
    result.update(
        status="HEADING_EPOCH_BINDING_PASS_WITH_AUDIT_REPAIR"
        if all(comparisons.values())
        else "HEADING_EPOCH_BINDING_FAIL_WITH_AUDIT_REPAIR",
        source_unchanged=False,
        source_unchanged_through_original_trial_and_audit=True,
        physical_raw_files_unchanged=True,
        source_changes=changes,
        audit_repair={
            "reason": "Original audit reserialized CRLF rows with LF line endings",
            "scope": "Delete only epoch metadata bytes; preserve all other bytes and line endings",
            "original_manifest_sha256": digest(original),
            "auditor_sha256": digest(ROOT / "tools/audit_heading_source_epoch.py"),
            "baseline_rows": len(a.splitlines()),
            "bound_rows": len(b.splitlines()),
            "baseline_crlf_rows": a.count(b"\r\n"),
            "bound_crlf_rows": b.count(b"\r\n"),
            "physical_retries": 0,
            "threshold_changes": 0,
        },
    )
    save(path, result)
    print(result["status"])
    print(result["comparisons"])
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    audit(parser.parse_args().manifest)
