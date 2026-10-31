"""Frozen known-scene formal-plant integration of the optional position-seed shadow."""

import argparse
import concurrent.futures
import copy
import json
import traceback
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT
from navigation.heading_shadow import (
    CORRELATED_POSITION_MODEL,
    GUARDED_POSITION_MODEL,
    POSITION_MODEL,
    REBUILD_POSITION_MODEL,
)
from navigation.heading_shadow_transport import NUMERIC_ONLY_MODEL
from tools.accept_heading_bias_application import certificates
from tools.accept_heading_bias_failure import records, run_case
from tools.accept_heading_calibration_validation import save
from tools.accept_heading_shadow import audit_reference
from tools.design_heading_calibration import digest

SPEC = ROOT / "configs/autonomy/heading_position_physical_v1.json"


def case_spec(spec, task):
    result = copy.deepcopy(spec)
    result["physical_design"].update(task.get("physical_design_override", {}))
    return result


def monitor_checks(events, report, log, task, reference_count):
    cfg = task["heading_shadow"]
    accepted = [e for e in events if e.get("event") == "RESULT_ACCEPTED"]
    ends = sorted(e["metadata"]["window_end_s"] for e in accepted)
    weak = task["expectation"] == "WEAK_REFUSAL"
    expected = task["expected_accepted_status"]
    failure = task.get("expected_failure")
    seed_model = (
        "POSITION_IMU_CORRELATED_GLS_SEED_V2"
        if cfg["monitor"]["model"]
        in (CORRELATED_POSITION_MODEL, GUARDED_POSITION_MODEL, REBUILD_POSITION_MODEL)
        else "POSITION_IMU_CURVATURE_SEED_V1"
    )
    envelope_origin = (
        "CORRELATED_POSITION_IMU_SEED_NOT_COARSE_ALIGNMENT"
        if cfg["monitor"]["model"]
        in (CORRELATED_POSITION_MODEL, GUARDED_POSITION_MODEL, REBUILD_POSITION_MODEL)
        else "POSITION_IMU_SEED_NOT_FIRST_PACKET_ACCELEROMETER"
    )
    checks = {
        "explicit_position_seed_numeric_model": cfg["monitor"]["model"]
        in (
            POSITION_MODEL,
            CORRELATED_POSITION_MODEL,
            GUARDED_POSITION_MODEL,
            REBUILD_POSITION_MODEL,
        )
        and report["execution_model"] == NUMERIC_ONLY_MODEL,
        "required_windows_exactly_once": ends == task["required_window_ends_s"]
        and len({e["metadata"]["job_id"] for e in accepted}) == len(accepted),
        "truthful_expected_results": bool(accepted)
        and all(e["status"] == expected and e["available"] == (not weak) for e in accepted),
        "sensor_seed_actually_used": all(
            e["identification"].get("initialization", {}).get("model") == seed_model
            for e in accepted
        ),
        "fresh_owned_identity": all(
            e["metadata"]["generation"]
            == (
                task.get("record_generations", {}).get(e["metadata"].get("record_id"), -1)
                if cfg["monitor"]["model"] == REBUILD_POSITION_MODEL
                else 0
            )
            and e["metadata"]["primary_epoch"] == cfg["monitor"]["primary_epoch"]
            and e["metadata"]["reference_epoch"] == cfg["monitor"]["reference_epoch"]
            and abs(e["metadata"]["window_end_s"] - e["metadata"]["window_start_s"] - 20) < 1e-9
            and abs(e["time_s"] - e["metadata"]["window_end_s"] - e["result_age_s"]) < 1e-9
            and 0 <= e["result_age_s"] <= cfg["execution"]["maximum_result_age_s"] + 1e-9
            and e["worker_pid"] == report["owned_worker_pid"]
            and e["worker_pid"] != e["metadata"]["actor_pid"]
            for e in accepted
        ),
        "alarm_only": all(
            e["authority"] == "ALARM_ONLY_NO_CONTROL_OR_CERTIFICATE_ACTION" for e in events
        ),
        "bounded_raw_and_jobs": report["maximum_buffered_samples"] <= 4001
        and report["numeric_ring_capacity"] == 4001
        and report["retained_python_sensor_samples"] == 0
        and report["maximum_inflight_jobs"] == 1
        and report["maximum_pending_jobs"] <= 1,
        "observer_stopped_and_reaped": report["closed"]
        and not report["available"]
        and report["cleanup"]["worker_reaped"]
        and report["cleanup"]["receiver_reaped"]
        and report["cleanup"]["close_wall_s"] <= 2,
        "complete_bounded_logger": log["drained"]
        and log["submitted"] == log["written"] == reference_count + len(events)
        and log["worker_reaped"]
        and log["sender_reaped"]
        and log["maximum_pending_records"] <= log["capacity"]
        and log["close_wall_s"] <= 2
        and not log["terminated"],
    }
    if weak:
        checks["weak_motion_never_certifies"] = (
            all(
                e["identification"]["status"] == "UNAVAILABLE_SENSOR_INITIALIZATION"
                and e["identification"]["initialization"]["status"]
                == "INSUFFICIENT_CURVATURE_EXCITATION"
                for e in accepted
            )
            and report["alarms"] == 0
            and not report["last_sim_available"]
        )
    else:
        checks["final_local_gates_unchanged"] = all(
            e["identification"]["initialization"]["status"] == "SEEDED"
            and e["identification"]["local_envelope_origin"] == envelope_origin
            and e["identification"].get("local_correction_envelope_rad", float("inf"))
            <= cfg["monitor"]["calibration"]["maximum_linearization_correction_rad"]
            and e["identification"].get("whitened_residual_rms", float("inf"))
            <= cfg["monitor"]["decision"]["maximum_whitened_residual_rms"]
            for e in accepted
        )
        if cfg["monitor"]["model"] in (
            CORRELATED_POSITION_MODEL,
            GUARDED_POSITION_MODEL,
            REBUILD_POSITION_MODEL,
        ):
            checks["correlated_seed_explicit_origin_and_convergence"] = all(
                e["identification"]["local_envelope_origin"]
                == "CORRELATED_POSITION_IMU_SEED_NOT_COARSE_ALIGNMENT"
                and not e["identification"]["initialization"]["heading_inputs_used"]
                and e["identification"]["initialization"]["gyro_bias_convention"]
                == "ZERO_STARTING_POINT_ONLY_FREE_BIAS_IN_FINAL_FIT"
                and 0 < len(e["identification"]["initialization"]["iterations"]) <= 6
                and e["identification"]["initialization"]["iterations"][-1]["step_rad"] <= 1e-7
                for e in accepted
            )
    if cfg["monitor"]["model"] == REBUILD_POSITION_MODEL:
        checks["declared_record_identity_and_origin"] = all(
            e.get("record_id") == e["metadata"].get("record_id")
            and e["metadata"].get("record_id") in task["record_origins"]
            and e["metadata"].get("record_origin_s")
            == task["record_origins"].get(e["metadata"].get("record_id"))
            and e["metadata"]["window_start_s"] >= e["metadata"]["record_origin_s"] - 1e-9
            for e in accepted
        )
    if failure:
        failures = [e for e in events if e["status"] == failure["status"]]
        checks["source_fault_latched_no_resurrection"] = bool(failures) and report["latched"]
        checks["source_fault_latched_no_resurrection"] &= (
            abs(failures[0]["time_s"] - failure["time_s"]) < 1e-9 if failures else False
        )
        checks["source_fault_latched_no_resurrection"] &= all(
            e["time_s"] < failure["time_s"] for e in accepted
        )
        checks["source_fault_latched_no_resurrection"] &= (
            report["last_sim_status"] == failure["status"]
        )
    else:
        checks["no_unexpected_latched_failure"] = not report["latched"]
        if not weak:
            expired = {
                e["metadata"]["window_end_s"]
                for e in events
                if e.get("event") == "CONCLUSION_EXPIRED"
            }
            checks["earlier_conclusion_expires"] = set(task["required_expired_ends_s"]) <= expired
    return checks


def execute(task, spec, certificate, folder):
    return run_case(task, case_spec(spec, task), certificate, folder)


def audit(row, task):
    checks = {
        "original_physical_and_covariance_gates": row["status"]
        == "PREFIX_PASS_PENDING_REFUSAL_AUDIT"
    }
    if "physical_manifest" not in row:
        row.update(checks=checks, status="CASE_FAIL")
        return
    folder = Path(row["physical_manifest"]).parent
    manifest = json.loads(Path(row["physical_manifest"]).read_text())
    checks["primary_ready_completed"] = (
        manifest["status"] == "COMPLETED" and row["terminal"]["estimator_status"] == "READY"
    )
    checks["formal_plant_estimated_control_only"] = manifest[
        "physical_state_authority"
    ] == "FORMAL_PYTHON_PLANT" and set(manifest["accepted_controller_sources"]) == {"ESTIMATED"}
    if "heading_shadow" in task:
        events = records(folder / "heading-shadow.jsonl")
        reference = records(folder / "heading-reference.jsonl")
        report = manifest["heading_shadow_report"]
        log = manifest["heading_shadow_logging_report"]
        row.update(monitor_events=events, monitor_report=report, logging_report=log)
        checks.update(monitor_checks(events, report, log, task, len(reference)))
        reference_audit = audit_reference(folder, task["heading_shadow"]["sensor"])
        checks["independent_reference_reconstructed"] = reference_audit["passed"]
        row.update(
            monitor_events=events,
            monitor_report=report,
            logging_report=log,
            reference_audit=reference_audit,
        )
    else:
        checks["unrequested_service_absent"] = (
            "heading_shadow_report" not in manifest
            and "heading_shadow_logging_report" not in manifest
        )
    row.update(checks=checks, status="CASE_PASS" if all(checks.values()) else "CASE_FAIL")


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, value in spec["dependencies"].items():
        if digest(ROOT / name) != value:
            raise ValueError("Prerequisite changed: " + name)
    old = json.loads((ROOT / "configs/autonomy/heading_bias_application_v1.json").read_text())
    certificate = certificates(old)["positive"]
    folder = output_root / ("position-physical-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for directory in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / directory).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / "tests/unit/test_heading_position_physical.py",
        ROOT / "docs/navigation/heading_position_physical_protocol.md",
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
        "certificate": certificate,
        "results": [],
        "hard_realtime_verified": False,
    }
    target = folder / "manifest.json"
    save(target, result)
    print(folder, flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as executor:
        futures = {
            executor.submit(execute, t, spec, certificate, folder / t["id"]): t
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
                (folder / (task["id"] + "-error.txt")).write_text(
                    traceback.format_exc(), encoding="utf-8"
                )
            result["results"].append(row)
            save(target, result)
            print(row["id"], row["status"], flush=True)
    rows = {r["id"]: r for r in result["results"]}
    for task in spec["tasks"]:
        row = rows[task["id"]]
        (folder / task["id"]).mkdir(exist_ok=True)
        try:
            audit(row, task)
        except Exception as error:
            row.update(status="CASE_FAIL", audit_error=repr(error))
            (folder / task["id"] / "audit-error.txt").write_text(
                traceback.format_exc(), encoding="utf-8"
            )
        save(folder / task["id"] / "result.json", row)
    pairs = []
    for task in spec["tasks"]:
        if "paired_baseline" not in task:
            continue
        monitored = rows[task["id"]]
        baseline = rows[task["paired_baseline"]]
        identical = {}
        if "physical_manifest" in monitored and "physical_manifest" in baseline:
            a, b = (
                Path(monitored["physical_manifest"]).parent,
                Path(baseline["physical_manifest"]).parent,
            )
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
                "passed": len(identical) == 4 and all(identical.values()),
            }
        )
    result["no_control_authority_pairs"] = pairs
    result["historical_state_identical"] = (
        rows["nominal_baseline"].get("physical_audit", {}).get("physical_state_sha256")
        == spec["historical_state_sha256"]
    )
    result["physical_trial_count"] = sum(r["physical_trial_count"] for r in result["results"])
    result["physical_manifest_count"] = sum("physical_manifest" in r for r in result["results"])
    result["source_unchanged"] = all(digest(ROOT / name) == value for name, value in frozen.items())
    result["functional_passed"] = (
        len(rows) == len(spec["tasks"]) == result["physical_trial_count"] == 8
        and result["physical_manifest_count"] == 8
        and all(r["status"] == "CASE_PASS" for r in rows.values())
        and all(p["passed"] for p in pairs)
        and result["historical_state_identical"]
        and result["source_unchanged"]
    )
    result["callback_maxima_ms"] = {
        r["id"]: r["monitor_report"]["maximum_stream_callback_wall_s"] * 1000
        for r in rows.values()
        if "monitor_report" in r
    }
    result["finite_latency_target_met"] = len(result["callback_maxima_ms"]) == 5 and all(
        v <= spec["maximum_callback_target_ms"] for v in result["callback_maxima_ms"].values()
    )
    result["status"] = (
        "POSITION_SHADOW_PHYSICAL_PASS"
        if result["functional_passed"] and result["finite_latency_target_met"]
        else "POSITION_SHADOW_PHYSICAL_LATENCY_TARGET_NOT_MET"
        if result["functional_passed"]
        else "POSITION_SHADOW_PHYSICAL_FAIL"
    )
    save(target, result)
    print(result["status"], result["callback_maxima_ms"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
