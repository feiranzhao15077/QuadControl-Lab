"""Separate read-only re-audit of route timestamp/count boundary corrections."""

import argparse
import copy
import json
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from tools.accept_heading_calibration_validation import save
from tools.accept_heading_shadow_route import audit, input_checks
from tools.design_heading_calibration import digest


def run(original_path, output_root):
    original_hash = digest(original_path)
    original = json.loads(original_path.read_text())
    if original["protocol"]["protocol_id"] != "delivered-position-guard-longer-turning-route-v1":
        raise ValueError("Wrong campaign")
    spec = original["protocol"]
    tasks = {t["id"]: t for t in spec["tasks"]}
    result = {
        "status": "RUNNING",
        "scope": "READ_ONLY_REAUDIT_NOT_NEW_PHYSICAL_CAMPAIGN",
        "original_manifest": str(original_path),
        "original_manifest_sha256": original_hash,
        "original_status": original["status"],
        "physical_attempts_in_this_audit": 0,
        "numerical_threshold_changes": 0,
        "original_source_sha256": original["source_sha256"],
        "original_source_archive_sha256": original["source_archive_sha256"],
        "results": [],
    }
    runtime = all(
        digest(ROOT / n) == h
        for n, h in original["source_sha256"].items()
        if n.split("/")[0] in {"core", "controllers", "simulation", "estimation", "navigation"}
    )
    result["runtime_unchanged_since_measurement"] = runtime
    for source in original["results"]:
        row = copy.deepcopy(source)
        folder = Path(row["physical_manifest"]).parent
        raw_unchanged = all(
            digest(folder / n) == h for n, h in row["physical_files_sha256"].items()
        )
        row["status"] = (
            "PREFIX_PASS_PENDING_REFUSAL_AUDIT"
            if source["checks"]["original_physical_and_covariance_gates"]
            else "CASE_FAIL"
        )
        audit(row, tasks[row["id"]])
        manifest = json.loads((folder / "manifest.json").read_text())
        row["checks"].update(input_checks(manifest, spec, tasks[row["id"]]))
        row["checks"]["all_measured_files_unchanged"] = raw_unchanged
        result["results"].append(
            {
                "id": row["id"],
                "original_case_status": source["status"],
                "passed": all(row["checks"].values()),
                "checks": row["checks"],
                "reference_audit": row.get("reference_audit"),
            }
        )
    result["all_three_main_pairs_unchanged"] = len(
        original["no_control_authority_pairs"]
    ) == 3 and all(p["passed"] for p in original["no_control_authority_pairs"])
    result["finite_latency_target_met"] = original["finite_latency_target_met"]
    result["original_campaign_retained_unchanged"] = digest(original_path) == original_hash
    passed = (
        len(result["results"]) == 6
        and all(r["passed"] for r in result["results"])
        and all(
            result[k]
            for k in (
                "runtime_unchanged_since_measurement",
                "all_three_main_pairs_unchanged",
                "finite_latency_target_met",
                "original_campaign_retained_unchanged",
            )
        )
    )
    folder = output_root / ("route-reaudit-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    names = [
        "tools/accept_heading_shadow.py",
        "tools/accept_heading_shadow_route.py",
        "tools/reaudit_heading_shadow_route.py",
        "tests/unit/test_heading_shadow_route.py",
        "tests/unit/test_heading_reference_horizon.py",
        "docs/navigation/heading_shadow_route_reaudit.md",
    ]
    result["postaudit_source_sha256"] = {n: digest(ROOT / n) for n in names}
    with zipfile.ZipFile(folder / "postaudit-source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for n in names:
            archive.write(ROOT / n, n)
    result["postaudit_source_archive_sha256"] = digest(folder / "postaudit-source.zip")
    result["status"] = (
        "DELIVERED_POSITION_ROUTE_POSTAUDIT_PASS"
        if passed
        else "DELIVERED_POSITION_ROUTE_POSTAUDIT_FAIL"
    )
    save(folder / "manifest.json", result)
    print(folder, result["status"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--original-manifest", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run(args.original_manifest, args.output_root)
