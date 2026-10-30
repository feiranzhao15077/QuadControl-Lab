"""Read-only post-audit for the contradictory V1/V2 envelope-origin label check.

Preserve the original failed campaign, its measured source archive and all raw
files. Only the documented model-specific origin assertion changes; numerical
limits and all predeclared expectations are retained.
"""

import argparse
import copy
import json
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from tools.accept_heading_calibration_validation import save
from tools.accept_heading_position_physical import monitor_checks
from tools.design_heading_calibration import digest


def run(original_path, output_root):
    original_hash = digest(original_path)
    original = json.loads(original_path.read_text())
    if (
        original["protocol"]["protocol_id"]
        != "correlated-position-seed-fresh-map-noise-physical-holdout-v1"
    ):
        raise ValueError("Wrong campaign")
    spec = original["protocol"]
    rows = {r["id"]: r for r in original["results"]}
    result = {
        "status": "RUNNING",
        "scope": "POST_AUDIT_OF_EXISTING_PHYSICAL_RECORDS_NO_RERUN",
        "original_manifest": str(original_path),
        "original_manifest_sha256": original_hash,
        "original_status": original["status"],
        "original_source_sha256": original["source_sha256"],
        "original_source_archive_sha256": original["source_archive_sha256"],
        "physical_attempts_in_this_audit": 0,
        "correction": "MODEL_SPECIFIC_ENVELOPE_ORIGIN_AS_ALREADY_DECLARED_IN_FROZEN_PROTOCOL",
        "numerical_threshold_changes": 0,
        "results": [],
    }
    result["runtime_source_unchanged_since_measurement"] = all(
        digest(ROOT / n) == h
        for n, h in original["source_sha256"].items()
        if n.split("/")[0] in {"core", "controllers", "simulation", "estimation", "navigation"}
    )
    for task in spec["tasks"]:
        row = rows[task["id"]]
        folder = Path(row["physical_manifest"]).parent
        checks = copy.deepcopy(row["checks"])
        checks["all_recorded_physical_files_unchanged"] = all(
            digest(folder / n) == h for n, h in row["physical_files_sha256"].items()
        )
        if "heading_shadow" in task:
            # Re-read written records; do not trust an edited in-memory label.
            events = [
                json.loads(line)
                for line in (folder / "heading-shadow.jsonl").read_text().splitlines()
            ]
            refs = (folder / "heading-reference.jsonl").read_text().splitlines()
            manifest = json.loads((folder / "manifest.json").read_text())
            checks.update(
                monitor_checks(
                    events,
                    manifest["heading_shadow_report"],
                    manifest["heading_shadow_logging_report"],
                    task,
                    len(refs),
                )
            )
        result["results"].append(
            {
                "id": task["id"],
                "original_status": row["status"],
                "checks": checks,
                "passed": all(checks.values()),
            }
        )
    result["original_main_pairs_pass"] = len(original["no_control_authority_pairs"]) == 11 and all(
        p["passed"] for p in original["no_control_authority_pairs"]
    )
    result["finite_latency_target_met"] = original["finite_latency_target_met"]
    result["original_campaign_retained_unchanged"] = digest(original_path) == original_hash
    result["physical_attempts_in_original_campaign"] = original["physical_trial_count"]
    result["physical_manifests_in_original_campaign"] = original["physical_manifest_count"]
    passed = (
        all(r["passed"] for r in result["results"])
        and len(result["results"]) == 20
        and all(
            result[k]
            for k in (
                "runtime_source_unchanged_since_measurement",
                "original_main_pairs_pass",
                "finite_latency_target_met",
                "original_campaign_retained_unchanged",
            )
        )
    )
    folder = output_root / ("gls-position-reaudit-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    names = [
        "tools/accept_heading_position_physical.py",
        "tools/reaudit_heading_position_gls_physical.py",
        "tests/unit/test_heading_position_gls_seed.py",
        "docs/navigation/heading_position_gls_reaudit.md",
    ]
    result["postaudit_source_sha256"] = {n: digest(ROOT / n) for n in names}
    with zipfile.ZipFile(folder / "postaudit-source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in names:
            archive.write(ROOT / name, name)
    result["postaudit_source_archive_sha256"] = digest(folder / "postaudit-source.zip")
    result["status"] = (
        "CORRELATED_POSITION_PHYSICAL_POSTAUDIT_PASS"
        if passed
        else "CORRELATED_POSITION_PHYSICAL_POSTAUDIT_FAIL"
    )
    save(folder / "manifest.json", result)
    print(folder, result["status"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--original-manifest", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run(args.original_manifest, args.output_root)
