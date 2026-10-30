"""Frozen object/packed transport latency profiles and no-control closed-loop pairs."""

import argparse
import concurrent.futures
import json
import statistics
import traceback
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from tools.accept_heading_bias_application import certificates
from tools.accept_heading_bias_failure import run_case
from tools.accept_heading_calibration_validation import save
from tools.accept_heading_shadow_async import audit_case
from tools.design_heading_calibration import digest
from tools.profile_heading_shadow_latency import run as profile

SPEC = ROOT / "configs/autonomy/heading_shadow_latency_v1.json"


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    folder = output_root / ("packed-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / "tests/unit/test_heading_shadow_transport.py",
        ROOT / "tests/unit/test_heading_shadow_async.py",
        ROOT / "tests/unit/test_heading_shadow.py",
        ROOT / "docs/navigation/heading_shadow_latency_protocol.md",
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
    for model in spec["profile_models"]:
        path = profile(
            Path(spec["profile_campaign"]),
            folder / spec["profile_subdirectory"],
            spec["profile_repeats"],
            model,
        )
        result["profiles"].append(
            {
                "model": model,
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
                wanted = task["heading_shadow"]["execution"]["model"]
                row["transport_mode_correct"] = row["monitor_report"]["execution_model"] == wanted
                if not row["transport_mode_correct"]:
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
                    "files_bit_identical": identical,
                    "passed": all(identical.values()),
                }
            )
        result["no_control_authority_pairs"] = pairs
        object_profile, packed_profile = [p["result"] for p in result["profiles"]]
        object_max = [
            r["stages"]["complete_callback"]["maximum_ms"] for r in object_profile["runs"]
        ]
        packed_max = [
            r["stages"]["complete_callback"]["maximum_ms"] for r in packed_profile["runs"]
        ]
        physical_packed = [
            r
            for r in result["results"]
            if r.get("monitor_report", {}).get("numeric_ring_capacity", 0) > 0
        ]
        result["latency_evidence"] = {
            "object_replay_maxima_ms": object_max,
            "packed_replay_maxima_ms": packed_max,
            "median_maximum_ratio": statistics.median(packed_max) / statistics.median(object_max),
            "packed_physical_callback_maxima_ms": {
                r["id"]: r["monitor_report"]["maximum_stream_callback_wall_s"] * 1000
                for r in physical_packed
            },
        }
        evidence = result["latency_evidence"]
        result["finite_latency_targets_met"] = (
            max(packed_max) <= spec["maximum_callback_target_ms"]
            and max(evidence["packed_physical_callback_maxima_ms"].values())
            <= spec["maximum_callback_target_ms"]
            and evidence["median_maximum_ratio"] <= spec["maximum_median_ratio"]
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
        len(result["results"]) == 5
        and result["physical_trial_count"] == 5
        and result["source_unchanged"]
        and "audit_error" not in result
        and result["historical_state_identical"]
        and all(r["status"] == "CASE_PASS" for r in result["results"])
        and all(r["passed"] for r in result["no_control_authority_pairs"])
        and all(p["result"]["status"] == "LATENCY_PROFILE_COMPLETE" for p in result["profiles"])
    )
    result["functional_checks_passed"] = functional
    result["status"] = (
        "PACKED_SHADOW_LATENCY_PASS"
        if functional and result["finite_latency_targets_met"]
        else "PACKED_SHADOW_LATENCY_TARGET_NOT_MET"
        if functional
        else "PACKED_SHADOW_LATENCY_FAIL"
    )
    result["hard_realtime_verified"] = False
    save(target, result)
    print(result["status"], result.get("latency_evidence"), flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
