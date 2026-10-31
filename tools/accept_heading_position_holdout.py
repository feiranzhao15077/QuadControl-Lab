"""One-shot formal-plant regressions in fresh frozen maps and noise conditions."""

import argparse
import concurrent.futures
import copy
import json
import os
import traceback
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from navigation.forest import canonical
from navigation.heading_calibration_design import CalibrationPlan, geometry_bound
from navigation.recovery_independent import configuration
from navigation.world import World
from tools.accept_heading_bias_application import certificates
from tools.accept_heading_bias_failure import run_case
from tools.accept_heading_calibration_validation import save
from tools.accept_heading_position_physical import audit, case_spec
from tools.design_heading_calibration import digest

SPEC = ROOT / "configs/autonomy/heading_position_holdout_v1.json"
MAIN_FILES = ("samples.csv", "controls.jsonl", "estimation.jsonl", "heading-perturbation.jsonl")


def geometry_digest(case):
    import hashlib

    return hashlib.sha256(canonical(case).encode()).hexdigest()


def inputs(spec, task):
    effective = case_spec(spec, task)
    effective.update(noise_seed=task["noise_seed"], heading_seed=task["heading_seed"])
    scene = next(s for s in spec["scenes"] if s["case"]["id"] == task["scene_id"])
    if geometry_digest(scene["case"]) != scene["case_sha256"]:
        raise ValueError("Frozen scene changed")
    return effective, copy.deepcopy(scene["case"])


def preflight(spec):
    """Map-only checks; no sensor simulation, scores, or candidate physical runs."""
    _, _, inherited, _, _ = configuration("independent_1_38")
    ids = [t["id"] for t in spec["tasks"]]
    if len(ids) != len(set(ids)) or len(ids) != spec["expected_physical_attempts"]:
        raise ValueError("Duplicate or missing task")
    tasks = {t["id"]: t for t in spec["tasks"]}
    result = {}
    for task in spec["tasks"]:
        effective, case = inputs(spec, task)
        d = effective["physical_design"]
        plan = CalibrationPlan(
            case["start_m"], d["distance_m"], d["cycles"], d["segment_duration_s"], d["hold_s"]
        )
        result[task["id"]] = geometry_bound(plan, World(case, inherited))
        if not result[task["id"]]["known_map_envelope_free"]:
            raise ValueError("Frozen reference intersects inflated geometry")
        if "paired_baseline" in task:
            base = tasks[task["paired_baseline"]]
            excluded = {
                "id",
                "heading_shadow",
                "paired_baseline",
                "expectation",
                "expected_accepted_status",
                "required_window_ends_s",
                "required_expired_ends_s",
                "expected_failure",
            }
            if {k: v for k, v in task.items() if k not in excluded} != {
                k: v for k, v in base.items() if k not in excluded
            }:
                raise ValueError("Physical pair differs outside the shadow")
    return result


def execute(task, spec, certificate, folder):
    effective, case = inputs(spec, task)
    return run_case(task, effective, certificate, folder, physical_case=case)


def input_checks(manifest, spec, task):
    _, case = inputs(spec, task)
    protocol = manifest["estimated_protocol"]
    # Hash the actual scene payload written by the runner, not merely its ID.
    _, _, inherited, _, _ = configuration("independent_1_38")
    _, scene_hash = World(case, inherited).payload([case["start_m"]])
    return {
        "declared_scene_payload": manifest["world_sha256"] == scene_hash,
        "declared_measurement_seed": protocol["measurement_noise"]["seed"] == task["noise_seed"],
        "declared_heading_seed": protocol["heading_perturbation"]["seed"] == task["heading_seed"],
        "declared_reference_seed": "heading_shadow" not in task
        or protocol["heading_shadow"]["sensor"]["seed"] == task["heading_shadow"]["sensor"]["seed"],
    }


def final_checks(result, spec):
    rows = result["results"]
    monitored = sum("heading_shadow" in t for t in spec["tasks"])
    return {
        "all_attempts_retained": len(rows)
        == spec["expected_physical_attempts"]
        == result["physical_trial_count"]
        == result["physical_manifest_count"],
        "all_prescribed_cases_pass": len({r["id"] for r in rows}) == len(spec["tasks"])
        and all(r["status"] == "CASE_PASS" for r in rows),
        "every_shadow_has_identical_main_pair": len(result["no_control_authority_pairs"])
        == monitored
        and all(p["passed"] for p in result["no_control_authority_pairs"]),
        "source_unchanged": result["source_unchanged"],
    }


def run(
    output_root,
    *,
    spec_path=None,
    preflight_fn=preflight,
    execute_fn=execute,
    audit_fn=audit,
    input_checks_fn=input_checks,
):
    spec = json.loads((SPEC if spec_path is None else spec_path).read_text())
    environment = {name: os.environ.get(name) for name in spec["environment"]}
    if environment != spec["environment"]:
        raise ValueError("Declared numerical thread environment is not active")
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    map_checks = preflight_fn(spec)
    old = json.loads((ROOT / "configs/autonomy/heading_bias_application_v1.json").read_text())
    certificate = certificates(old)["positive"]
    folder = output_root / ("position-holdout-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for directory in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / directory).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / name
        for name in (
            "tests/unit/test_heading_position_holdout.py",
            "docs/navigation/heading_position_holdout_protocol.md",
            "requirements-autonomy.lock.txt",
        )
    ]
    paths += [ROOT / name for name in spec.get("additional_freeze_files", [])]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    result = {
        "status": "RUNNING",
        "protocol": spec,
        "environment": environment,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "certificate": certificate,
        "map_preflight": map_checks,
        "results": [],
        "hard_realtime_verified": False,
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as executor:
        futures = {
            executor.submit(execute_fn, t, spec, certificate, folder / t["id"]): t
            for t in spec["tasks"]
        }
        for future in concurrent.futures.as_completed(futures):
            task = futures[future]
            try:
                row = future.result()
            except Exception as error:
                row = {
                    "id": task["id"],
                    "status": "CASE_ERROR",
                    "physical_trial_count": 1,
                    "error": repr(error),
                }
                (folder / (task["id"] + "-error.txt")).write_text(traceback.format_exc())
            result["results"].append(row)
            save(target, result)
            print(row["id"], row["status"], flush=True)
    rows = {r["id"]: r for r in result["results"]}
    for task in spec["tasks"]:
        row = rows[task["id"]]
        (folder / task["id"]).mkdir(exist_ok=True)
        try:
            audit_fn(row, task)
            if "physical_manifest" in row:
                manifest = json.loads(Path(row["physical_manifest"]).read_text())
                row["checks"].update(input_checks_fn(manifest, spec, task))
                row["status"] = "CASE_PASS" if all(row["checks"].values()) else "CASE_FAIL"
        except Exception as error:
            row.update(status="CASE_FAIL", audit_error=repr(error))
            (folder / task["id"] / "audit-error.txt").write_text(traceback.format_exc())
        save(folder / task["id"] / "result.json", row)
    pairs = []
    for task in spec["tasks"]:
        if "paired_baseline" not in task:
            continue
        a, b = rows[task["id"]], rows[task["paired_baseline"]]
        same = {}
        if "physical_manifest" in a and "physical_manifest" in b:
            x, y = Path(a["physical_manifest"]).parent, Path(b["physical_manifest"]).parent
            same = {
                n: (x / n).read_bytes() == (y / n).read_bytes()
                for n in spec.get("main_trace_files", MAIN_FILES)
            }
        pairs.append(
            {
                "case": task["id"],
                "baseline": task["paired_baseline"],
                "files_bit_identical": same,
                "passed": len(same) == len(spec.get("main_trace_files", MAIN_FILES))
                and all(same.values()),
            }
        )
    result["no_control_authority_pairs"] = pairs
    result["physical_trial_count"] = sum(r["physical_trial_count"] for r in rows.values())
    result["physical_manifest_count"] = len(list(folder.glob("*/flight/*/manifest.json")))
    result["source_unchanged"] = all(digest(ROOT / n) == v for n, v in frozen.items())
    result["checks"] = final_checks(result, spec)
    result["functional_passed"] = all(result["checks"].values())
    result["callback_maxima_ms"] = {
        r["id"]: r["monitor_report"]["maximum_stream_callback_wall_s"] * 1000
        for r in rows.values()
        if "monitor_report" in r
    }
    result["finite_latency_target_met"] = len(result["callback_maxima_ms"]) == len(pairs) and all(
        v <= spec["maximum_callback_target_ms"] for v in result["callback_maxima_ms"].values()
    )
    result["status"] = (
        "POSITION_SHADOW_PHYSICAL_HOLDOUT_PASS"
        if result["functional_passed"] and result["finite_latency_target_met"]
        else "POSITION_SHADOW_PHYSICAL_HOLDOUT_LATENCY_TARGET_NOT_MET"
        if result["functional_passed"]
        else "POSITION_SHADOW_PHYSICAL_HOLDOUT_FAIL"
    )
    save(target, result)
    print(result["status"], result["callback_maxima_ms"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
