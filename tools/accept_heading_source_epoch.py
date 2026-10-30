"""Frozen closed-loop epoch binding and metadata-only source replacement."""

import argparse
import concurrent.futures
import csv
import json
import traceback
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from tools.accept_heading_bias_application import certificates
from tools.accept_heading_bias_failure import records, run_case
from tools.accept_heading_calibration_validation import save
from tools.audit_heading_source_epoch import without_epoch_metadata
from tools.design_heading_calibration import digest

SPEC = ROOT / "configs/autonomy/heading_source_epoch_v1.json"


def audit_case(row, task, baseline):
    flight = Path(row["physical_manifest"]).parent
    manifest = json.loads(Path(row["physical_manifest"]).read_text())
    checks = {
        "prefix_physical_and_covariance_gates": row["status"]
        == "PREFIX_PASS_PENDING_REFUSAL_AUDIT",
        "only_estimated_control": set(manifest["accepted_controller_sources"]) == {"ESTIMATED"},
        "single_formal_plant": manifest["physical_state_authority"] == "FORMAL_PYTHON_PLANT",
    }
    terminal = row["terminal"]
    estimates = records(flight / "estimation.jsonl")
    headings = records(flight / "heading-perturbation.jsonl")
    if "refusal_s" in task:
        when = task["refusal_s"]
        rejected = [r for r in records(flight / "events.jsonl") if r["kind"] == "sensor_rejected"]
        controls = records(flight / "controls.jsonl")
        with (flight / "samples.csv").open(encoding="utf-8") as stream:
            samples = list(csv.DictReader(stream))
        prefix = {
            name: (baseline / name).read_bytes().startswith((flight / name).read_bytes())
            for name in ("samples.csv", "controls.jsonl", "heading-perturbation.jsonl")
        }
        source_rows = records(flight / "heading-source.jsonl")
        expected_epoch = task["heading_source"]["changes"][0]["epoch"]
        checks.update(
            refused_on_metadata_only=len(rejected) == 1
            and rejected[0]["time_s"] == when
            and "epoch" in rejected[0]["reason"]
            and "NIS" not in rejected[0]["reason"],
            rejected_epoch_retained=rejected[0]["heading_sensor_epoch"] == expected_epoch
            and source_rows[-1]["time_s"] == when
            and source_rows[-1]["sensor_epoch"] == expected_epoch,
            terminal_invalid_and_no_freshness_renewal=terminal["estimator_status"] == "INVALID"
            and terminal["rejected_at_s"] == when
            and terminal["heading_time_s"] < when,
            no_estimate_or_control_at_refusal=max(r["time_s"] for r in estimates) < when
            and max(r["time_s"] for r in controls) < when,
            no_physics_after_refusal=len(samples) == round(when / manifest["dt_physics_s"])
            and float(samples[-1]["sim_time_s"]) == when,
            task_failed_airborne=manifest["status"] == "FAILED"
            and not manifest["completed_landing"]
            and manifest["disarmed_at_s"] is None,
            no_numeric_heading_change=all(prefix.values()),
        )
        row["numeric_prefix_identical"] = prefix
        row["rejection"] = rejected
        row["source_last_record"] = source_rows[-1]
    else:
        checks.update(
            completed_ready=manifest["status"] == "COMPLETED"
            and terminal["estimator_status"] == "READY"
        )
    if task.get("bound_epoch"):
        epoch = task["heading_source"]["initial_epoch"]
        checks["all_accepted_heading_epochs_match_certificate"] = all(
            r.get("heading_sensor_epoch") == epoch
            for r in estimates
            if r["heading_fix"] is not None
        )
        checks["all_accepted_epochs_logged"] = all("heading_sensor_epoch" in r for r in estimates)
    row["epoch_audit"] = {
        "passed": all(checks.values()),
        "checks": checks,
        "heading_measurements": len(headings),
    }
    return row


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    old_spec = json.loads((ROOT / "configs/autonomy/heading_bias_application_v1.json").read_text())
    certificate = certificates(old_spec)["positive"]
    folder = output_root / ("epoch-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / "tests/unit/test_heading_source_epoch.py",
        ROOT / "docs/navigation/heading_source_epoch_protocol.md",
        ROOT / "requirements-autonomy.lock.txt",
    ]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    result = {
        "status": "RUNNING",
        "protocol": spec,
        "certificate": certificate,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "results": [],
    }
    path = folder / "manifest.json"
    save(path, result)
    print(folder, flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as executor:
        futures = [
            executor.submit(run_case, task, spec, certificate, folder / task["id"])
            for task in spec["tasks"]
        ]
        for future in concurrent.futures.as_completed(futures):
            result["results"].append(future.result())
            save(path, result)
            print(result["results"][-1]["id"], result["results"][-1]["status"], flush=True)
    rows = {r["id"]: r for r in result["results"]}
    try:
        baseline = Path(rows["legacy_nominal"]["physical_manifest"]).parent
        bound = Path(rows["bound_nominal"]["physical_manifest"]).parent
        for task in spec["tasks"]:
            row = audit_case(rows[task["id"]], task, baseline)
            if "refusal_s" in task:
                row["bound_estimate_prefix_identical"] = (
                    (bound / "estimation.jsonl")
                    .read_bytes()
                    .startswith(
                        (Path(row["physical_manifest"]).parent / "estimation.jsonl").read_bytes()
                    )
                )
                row["epoch_audit"]["passed"] &= row["bound_estimate_prefix_identical"]
            row["status"] = "CASE_PASS" if row["epoch_audit"]["passed"] else "CASE_FAIL"
            save(folder / task["id"] / "result.json", row)
        comparison = {}
        for name in ("samples.csv", "controls.jsonl", "heading-perturbation.jsonl"):
            comparison[name] = (baseline / name).read_bytes() == (bound / name).read_bytes()
        comparison["estimate_trace_after_removing_metadata"] = (
            without_epoch_metadata((bound / "estimation.jsonl").read_bytes())
            == (baseline / "estimation.jsonl").read_bytes()
        )
        spec_old = json.loads(
            (ROOT / "results/autonomy/heading_bias_failure_summary.json").read_text()
        )
        nominal_old = next(r for r in spec_old["results"] if r["id"] == "nominal")
        comparison["historical_legacy_state_digest"] = (
            rows["legacy_nominal"]["physical_audit"]["physical_state_sha256"]
            == nominal_old["physical_audit"]["physical_state_sha256"]
        )
        result["comparisons"] = comparison
    except Exception as error:
        result["audit_error"] = repr(error)
        (folder / "audit-error.txt").write_text(traceback.format_exc(), encoding="utf-8")
    result["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
    result["physical_trial_count"] = sum(r["physical_trial_count"] for r in rows.values())
    passed = (
        len(rows) == 4
        and result["physical_trial_count"] == 4
        and result["source_unchanged"]
        and "audit_error" not in result
        and all(result["comparisons"].values())
        and all(r["status"] == "CASE_PASS" for r in rows.values())
    )
    result["status"] = "HEADING_EPOCH_BINDING_PASS" if passed else "HEADING_EPOCH_BINDING_FAIL"
    save(path, result)
    print(result["status"], flush=True)
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
