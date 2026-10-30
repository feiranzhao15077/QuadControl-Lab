"""Frozen paired closed-loop development of pre-calibrated heading fusion."""

import argparse
import concurrent.futures
import contextlib
import copy
import json
import traceback
import uuid
import zipfile
from pathlib import Path

import numpy as np

from navigation.benchmark import ROOT, run_scenario
from navigation.heading_bias_application import MODEL, make_certificate
from navigation.heading_calibration_design import CalibrationPlan
from navigation.heading_calibration_endurance import IndependentTrialCutoff
from navigation.recovery_independent import configuration
from navigation.world import ContinuousAudit, World
from tools.accept_heading_calibration_endurance import EnduranceMission
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import audit_probe, digest, tracking_probe

SPEC = ROOT / "configs/autonomy/heading_bias_application_v1.json"


def certificates(spec):
    validation = json.loads(
        (ROOT / "results/autonomy/heading_calibration_validation_summary.json").read_text()
    )
    result = {}
    for key in ("positive", "negative", "zero"):
        case = next(c for c in validation["results"] if c["id"] == key + "_new_seed")
        trace = Path(case["physical_manifest"]).parent / "estimation.jsonl"
        expected = case["physical_files_sha256"][trace.name]
        if digest(trace) != expected:
            raise ValueError("Calibration raw trace changed")
        result[key] = make_certificate(
            case["sensor_only_identification"],
            complete=case["sensor_record_complete"],
            trace_sha256=expected,
            sensor_epoch=spec["epochs"][key],
            calibration_session=case["id"],
        )
    weak = json.loads((ROOT / "results/autonomy/heading_observability_summary.json").read_text())
    case = next(c for c in weak["cases"] if c["id"] == "heading_combined_seed1")
    trace = Path(case["input_folder"]) / "estimation.jsonl"
    expected = case["sensor_inputs_sha256"][trace.name]
    if digest(trace) != expected:
        raise ValueError("Weak calibration trace changed")
    result["weak"] = make_certificate(
        case["windows"][0],
        complete=True,
        trace_sha256=expected,
        sensor_epoch=spec["epochs"]["positive"],
        calibration_session="earlier-ten-second-window",
    )
    return result


def covariance_audit(folder, active, certificate):
    minimum = float("inf")
    maximum_variance_change = 0.0
    count = 0
    raw = {}
    with (folder / "heading-perturbation.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            r = json.loads(line)
            raw[round(r["time_s"], 9)] = r["heading_fix_rad"]
    with (folder / "estimation.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            r = json.loads(line)
            if r["heading_fix"] is not None and r["heading_fix"] != raw[round(r["time_s"], 9)]:
                raise ValueError("Raw heading was rewritten at the sensor boundary")
            if not active:
                if "heading_consider_covariance" in r:
                    raise ValueError("Disabled calibration changed filter dimension")
                continue
            p = np.asarray(r["heading_consider_covariance"])
            if p.shape != (10, 10) or not np.allclose(p, p.T, atol=1e-14, rtol=0):
                raise ValueError("Invalid full consider covariance")
            minimum = min(minimum, float(np.linalg.eigvalsh(p).min()))
            maximum_variance_change = max(
                maximum_variance_change, abs(p[9, 9] - certificate["std_rad"] ** 2)
            )
            if r["shared_heading_bias_mean_rad"] != certificate["mean_rad"]:
                raise ValueError("Calibration mean changed online")
            np.testing.assert_allclose(
                p[:9, 9], r["state_heading_bias_cross_covariance"], atol=1e-18
            )
            count += 1
    passed = not active or (count > 0 and minimum >= -1e-10 and maximum_variance_change <= 1e-14)
    return {
        "passed": passed,
        "active_rows": count,
        "minimum_covariance_eigenvalue": minimum if active else None,
        "maximum_shared_variance_change_rad2": maximum_variance_change,
        "raw_heading_unchanged": True,
    }


def run_case(task, spec, certs, folder):
    folder = Path(folder)
    folder.mkdir()
    result = {"id": task["id"], "physical_trial_count": 1, "status": "STARTED"}
    target, progress = folder / "result.json", folder / "progress.json"
    save(target, result)
    save(progress, {"phase": "PHYSICAL", "time_s": 0.0})
    with (folder / "run.log").open("x", encoding="utf-8") as log, contextlib.redirect_stdout(log):
        try:
            _, _, inherited, case, _ = configuration("independent_1_38")
            world = World(case, inherited)
            if task.get("historical"):
                old = json.loads(
                    (ROOT / "configs/autonomy/heading_calibration_design_v1.json").read_text()
                )
                probe = tracking_probe(
                    {"distance_m": 0.35, "segment_duration_s": 4.15},
                    inherited,
                    case,
                    world,
                    old,
                    folder,
                )
                result.update(physical_manifest=probe["manifest"], physical_audit=probe["audit"])
                passed = (
                    probe["audit"]["status"] == "PROBE_AUDIT_PASS"
                    and probe["audit"]["physical_state_sha256"] == spec["historical_state_sha256"]
                )
            else:
                base = json.loads(
                    (ROOT / "configs/autonomy/heading_calibration_endurance_v1.json").read_text()
                )
                noise, heading = (
                    copy.deepcopy(base["measurement_noise"]),
                    copy.deepcopy(base["heading_perturbation"]),
                )
                noise["seed"], heading["seed"] = task["noise_seed"], task["heading_seed"]
                heading["bias_rad"] = task["bias_rad"]
                protocol = {
                    k: inherited[k]
                    for k in [
                        "world_min_enu_m",
                        "world_max_enu_m",
                        "body_envelope_radius_m",
                        "minimum_surface_clearance_m",
                        "tracking_budget_m",
                        "braking_reserve_m",
                    ]
                }
                protocol.update(
                    protocol_id=spec["protocol_id"],
                    flight_gate_overrides={
                        "tracking_max_m": 0.1,
                        "maximum_speed_mps": 0.25,
                        "reference_speed_mps": 0.18,
                        "reference_acceleration_mps2": 0.15,
                        "reference_jerk_mps3": 0.3,
                    },
                    reference_limit_overrides=base["reference_limits"],
                    estimator_noise_matching=inherited["estimator_noise_matching"],
                    guarded_covariance=inherited["guarded_covariance"],
                    heading_perturbation=heading,
                )
                cert = certs.get(task.get("certificate"))
                if cert is not None:
                    protocol["heading_bias_application"] = {
                        "model": MODEL,
                        "certificate": cert,
                        "sensor_epoch": spec["epochs"][task["epoch"]],
                        "application_session": task["id"],
                        "initialization": "INDEPENDENT_STATIONARY_RECORD",
                    }
                design = spec["physical_design"]
                plan = CalibrationPlan(
                    case["start_m"],
                    design["distance_m"],
                    design["cycles"],
                    design["segment_duration_s"],
                    design["hold_s"],
                )
                scene, scene_hash = world.payload([case["start_m"]])
                scenario = {
                    "id": task["id"],
                    "initial_position_m": case["start_m"],
                    "initial_velocity_mps": [0.0, 0.0, 0.0],
                    "start_on_ground": False,
                    "waypoints_m": [case["start_m"]],
                    "hold_s": design["hold_s"],
                    "land": False,
                }
                mission = EnduranceMission(
                    scenario,
                    world,
                    {"calibration": design},
                    protocol,
                    scene,
                    scene_hash,
                    ContinuousAudit(world),
                )
                cutoff = IndependentTrialCutoff(base["probe_gates"])
                next_s = 0.0

                def committed(sample):
                    nonlocal next_s
                    cutoff(sample)
                    if sample.sim_time_s >= next_s:
                        save(progress, {"phase": "PHYSICAL", "time_s": sample.sim_time_s})
                        next_s = sample.sim_time_s + 5.0

                error = None
                try:
                    run_scenario(
                        task["id"],
                        output_root=folder / "flight",
                        estimated=True,
                        mission=mission,
                        measurement_noise=noise,
                        on_sample=committed,
                    )
                except Exception as exception:
                    error = repr(exception)
                    (folder / "physical-exception.txt").write_text(
                        traceback.format_exc(), encoding="utf-8"
                    )
                paths = list((folder / "flight").glob("estimated-nav-*/manifest.json"))
                if len(paths) != 1:
                    raise ValueError("Expected exactly one physical attempt")
                flight_path = paths[0]
                manifest = json.loads(flight_path.read_text())
                save(progress, {"phase": "AUDIT"})
                result.update(
                    physical_manifest=str(flight_path),
                    physical_exception=error,
                    independent_numeric_cutoff=cutoff.violation,
                )
                result["physical_audit"] = audit_probe(flight_path.parent, manifest, plan, base)
                result["physical_audit"]["scope"] = (
                    "INDEPENDENT_FRESH_INITIALIZATION_PRIOR_HEADING_APPLICATION_DEVELOPMENT"
                )
                report = manifest.get(
                    "heading_bias_application", {"active": False, "decision": "LEGACY_BASELINE"}
                )
                result["admission"] = report
                result["covariance_audit"] = covariance_audit(
                    flight_path.parent, report["active"], cert
                )
                passed = (
                    result["physical_audit"]["status"] == "PROBE_AUDIT_PASS"
                    and report["decision"] == task["expected_admission"]
                    and result["covariance_audit"]["passed"]
                )
                result["physical_files_sha256"] = {
                    p.name: digest(p)
                    for p in [
                        flight_path,
                        flight_path.parent / "samples.csv",
                        flight_path.parent / "estimation.jsonl",
                        flight_path.parent / "controls.jsonl",
                        flight_path.parent / "heading-perturbation.jsonl",
                    ]
                }
            result["status"] = "CASE_PASS" if passed else "CASE_FAIL"
        except Exception as exception:
            result["status"], result["error"] = "CASE_ERROR", repr(exception)
            (folder / "exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
        save(target, result)
        save(progress, {"phase": result["status"]})
    return result


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    certs = certificates(spec)
    folder = output_root / ("application-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "controllers", "simulation", "estimation", "navigation")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / p
        for p in [
            "tools/accept_heading_bias_application.py",
            "tools/accept_heading_calibration_endurance.py",
            "tools/accept_heading_calibration_validation.py",
            "tools/design_heading_calibration.py",
            "tests/unit/test_heading_bias_application.py",
            "docs/navigation/heading_bias_application_protocol.md",
            "requirements-autonomy.lock.txt",
        ]
    ]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    result = {
        "status": "RUNNING",
        "protocol": spec,
        "certificates": certs,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "results": [],
    }
    path = folder / "manifest.json"
    save(path, result)
    print(folder, flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as executor:
        futures = [
            executor.submit(run_case, task, spec, certs, folder / task["id"])
            for task in spec["tasks"]
        ]
        for future in concurrent.futures.as_completed(futures):
            result["results"].append(future.result())
            save(path, result)
            print(result["results"][-1]["id"], result["results"][-1]["status"], flush=True)
    rows = {r["id"]: r for r in result["results"]}
    comparisons = []
    for corrected, baseline in [
        ("positive_enabled", "positive_baseline"),
        ("negative_enabled", "negative_baseline"),
    ]:
        if any(rows[k]["status"] != "CASE_PASS" for k in (corrected, baseline)):
            comparisons.append({"case": corrected, "passed": False, "reason": "Paired case failed"})
            continue
        a = rows[corrected]["physical_audit"]["maximum_attitude_estimation_rms_deg"]
        b = rows[baseline]["physical_audit"]["maximum_attitude_estimation_rms_deg"]
        comparisons.append(
            {
                "case": corrected,
                "rms_deg": a,
                "baseline_rms_deg": b,
                "passed": a <= spec["maximum_corrected_rms_deg"]
                and a <= spec["maximum_rms_ratio"] * b,
            }
        )
    for guarded, baseline in [
        ("zero_guarded", "zero_baseline"),
        ("weak_guarded", "positive_baseline"),
    ]:
        if any(rows[k]["status"] != "CASE_PASS" for k in (guarded, baseline)):
            comparisons.append({"case": guarded, "passed": False, "reason": "Paired case failed"})
            continue
        a, b = rows[guarded], rows[baseline]
        comparisons.append(
            {
                "case": guarded,
                "physical_bit_identical": a["physical_audit"]["physical_state_sha256"]
                == b["physical_audit"]["physical_state_sha256"],
                "estimate_trace_bit_identical": a["physical_files_sha256"]["estimation.jsonl"]
                == b["physical_files_sha256"]["estimation.jsonl"],
            }
        )
        comparisons[-1]["passed"] = (
            comparisons[-1]["physical_bit_identical"]
            and comparisons[-1]["estimate_trace_bit_identical"]
        )
    result["comparisons"] = comparisons
    result["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
    result["physical_trial_count"] = sum(r["physical_trial_count"] for r in result["results"])
    passed = (
        len(result["results"]) == 8
        and result["physical_trial_count"] == 8
        and all(r["status"] == "CASE_PASS" for r in result["results"])
        and all(c["passed"] for c in comparisons)
        and result["source_unchanged"]
    )
    result["status"] = (
        "PRIOR_HEADING_APPLICATION_PASS" if passed else "PRIOR_HEADING_APPLICATION_FAIL"
    )
    save(path, result)
    print(result["status"], flush=True)
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
