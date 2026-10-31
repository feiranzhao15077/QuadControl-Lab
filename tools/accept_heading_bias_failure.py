"""Frozen preflight refusals and closed-loop common heading bias changes."""

import argparse
import concurrent.futures
import contextlib
import copy
import csv
import json
import math
import traceback
import uuid
import zipfile
from pathlib import Path

import numpy as np

from core.state import euler_zyx_from_quaternion
from navigation.benchmark import ROOT, run_scenario
from navigation.covariance_matching import matched_estimator
from navigation.heading_bias_application import MODEL, certificate_id, create_estimator
from navigation.heading_calibration_design import CalibrationPlan
from navigation.heading_calibration_endurance import IndependentTrialCutoff
from navigation.heading_perturbation import STEP_MODEL
from navigation.recovery_independent import configuration
from navigation.world import ContinuousAudit, World
from tools.accept_heading_bias_application import certificates, covariance_audit
from tools.accept_heading_calibration_endurance import EnduranceMission
from tools.accept_heading_calibration_validation import save
from tools.design_heading_calibration import audit_probe, digest

SPEC = ROOT / "configs/autonomy/heading_bias_failure_v1.json"


def estimator_configuration():
    base = json.loads((ROOT / "configs/autonomy/phase3_estimated_navigation.json").read_text())[
        "estimator"
    ]
    config = matched_estimator(
        base, {"position_std_m": 0.005, "accel_density": 0.001, "gyro_density": 0.00005}
    )
    config.update(
        position_rejection_policy="BOUNDED_SINGLE_POSITION_REJECTION_V1",
        initial_position_budget_m=0.05,
    )
    return config


def application(certificate, session):
    return {
        "model": MODEL,
        "certificate": copy.deepcopy(certificate),
        "sensor_epoch": certificate["sensor_epoch"],
        "application_session": session,
        "initialization": "INDEPENDENT_STATIONARY_RECORD",
    }


def preflight_checks(certificate, spec):
    results = []
    for task in spec["preflight"]:
        app = application(certificate, task["id"])
        field, value = task["field"], task["value"]
        if task.get("certificate_field"):
            app["certificate"][field] = value
            if task.get("recompute_digest"):
                fields = {k: v for k, v in app["certificate"].items() if k != "certificate_id"}
                app["certificate"]["certificate_id"] = certificate_id(fields)
        else:
            app[field] = certificate["calibration_session"] if value == "$CALIBRATION" else value
        row = {"id": task["id"], "physical_trial_count": 0, "scope": "ESTIMATOR_FACTORY_ONLY"}
        try:
            _, report = create_estimator(estimator_configuration(), app, gravity_mps2=9.80665)
            row.update(
                decision=report["decision"],
                active=report["active"],
                passed=report["decision"] == task.get("expected_decision") and not report["active"],
            )
        except ValueError as error:
            row.update(
                error=str(error), passed=task.get("expected_error", "!UNEXPECTED!") in str(error)
            )
        results.append(row)
    return results


def records(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def refusal_audit(folder, manifest, task, nominal_folder):
    when = task["change_s"]
    events = records(folder / "events.jsonl")
    rejected = [e for e in events if e["kind"] == "sensor_rejected"]
    estimates = records(folder / "estimation.jsonl")
    controls = records(folder / "controls.jsonl")
    headings = records(folder / "heading-perturbation.jsonl")
    with (folder / "samples.csv").open(encoding="utf-8") as stream:
        samples = list(csv.DictReader(stream))
    # Compare actual CSV bytes, including the physical state at the rejection
    # boundary. No physics step or control at/after the rejected observation.
    prefix_checks = {}
    for name in ("samples.csv", "estimation.jsonl", "controls.jsonl"):
        current = (folder / name).read_bytes()
        prefix_checks[name] = (nominal_folder / name).read_bytes().startswith(current)
    terminal = manifest["heading_bias_application_terminal"]
    innovation = rejected[0]["innovation_records"]["heading"] if len(rejected) == 1 else {}
    last_heading = headings[-1]
    config = manifest["estimated_protocol"]["heading_perturbation"]
    rng = np.random.Generator(np.random.PCG64(config["seed"]))
    states = {round(float(r["sim_time_s"]), 9): r for r in samples}
    reconstructed = True
    for row in headings:
        t = row["time_s"]
        yaw = (
            0.0
            if t == 0
            else euler_zyx_from_quaternion(
                np.array([float(states[round(t, 9)][k]) for k in ("qw", "qx", "qy", "qz")])
            )[2]
        )
        noise = float(rng.standard_normal() * config["std_rad"])
        bias = config["bias_rad"] + (config["bias_change_rad"] if t >= when - 1e-12 else 0.0)
        measured = math.atan2(math.sin(yaw + noise + bias), math.cos(yaw + noise + bias))
        reconstructed = reconstructed and (
            row["ideal_heading_audit_only_rad"] == yaw
            and row["noise_rad"] == noise
            and row["applied_bias_rad"] == bias
            and row["heading_fix_rad"] == measured
        )
    checks = {
        "heading_reconstructed_from_physical_csv_and_rng": reconstructed,
        "single_heading_rejection_at_change": len(rejected) == 1
        and rejected[0]["time_s"] == when
        and "NIS" in rejected[0]["reason"],
        "original_nis_gate": innovation.get("limit") == 10.83
        and innovation.get("nis", 0) > 10.83
        and innovation.get("accepted") is False,
        "original_white_heading_variance": innovation.get("measurement_variance") == 0.002**2,
        "terminal_invalid": terminal["estimator_status"] == "INVALID"
        and terminal["rejected_at_s"] == when
        and terminal["heading_time_s"] < when,
        "failed_not_landed": manifest["status"] == "FAILED"
        and not manifest["completed_landing"]
        and manifest["disarmed_at_s"] is None,
        "no_physics_after_refusal": len(samples) == round(when / manifest["dt_physics_s"])
        and float(samples[-1]["sim_time_s"]) == when,
        "no_rejected_estimate_or_control": max(r["time_s"] for r in estimates) < when
        and max(r["time_s"] for r in controls) < when,
        "estimated_only": set(manifest["accepted_controller_sources"]) == {"ESTIMATED"}
        and manifest["physical_state_authority"] == "FORMAL_PYTHON_PLANT",
        "no_failover": not any(e["kind"] == "position_failover" for e in events),
        "raw_step_preserved": last_heading["time_s"] == when
        and last_heading["bias_changed"]
        and last_heading["applied_bias_rad"] == 0.003 + task["bias_change_rad"]
        and rejected[0]["heading_fix"] == last_heading["heading_fix_rad"],
        "common_stream_prefix_identical": all(prefix_checks.values()),
    }
    return {
        "passed": all(checks.values()),
        "checks": checks,
        "prefix_bytes_identical": prefix_checks,
        "heading_nis": innovation.get("nis"),
        "physical_samples": len(samples),
        "rejected_at_s": terminal["rejected_at_s"],
        "last_accepted_heading_s": terminal["heading_time_s"],
        "last_control_s": max(r["time_s"] for r in controls),
        "scope": "NUMERIC_REFUSAL_WHILE_AIRBORNE; NO_SAFE_HOVER_OR_LANDING_CLAIM",
    }


def run_case(
    task,
    spec,
    certificate,
    folder,
    *,
    physical_case=None,
    reference_factory=None,
    mission_factory=EnduranceMission,
):
    folder = Path(folder)
    folder.mkdir()
    result = {"id": task["id"], "physical_trial_count": 1, "status": "STARTED"}
    save(folder / "result.json", result)
    with (folder / "run.log").open("x", encoding="utf-8") as log, contextlib.redirect_stdout(log):
        try:
            _, _, inherited, case, _ = configuration("independent_1_38")
            if physical_case is not None:
                # Explicit frozen harness input; the historical default is unchanged.
                case = copy.deepcopy(physical_case)
            base = json.loads(
                (ROOT / "configs/autonomy/heading_calibration_endurance_v1.json").read_text()
            )
            noise, heading = (
                copy.deepcopy(base["measurement_noise"]),
                copy.deepcopy(base["heading_perturbation"]),
            )
            noise["seed"], heading["seed"] = spec["noise_seed"], spec["heading_seed"]
            if "change_s" in task:
                heading.update(
                    model=STEP_MODEL,
                    change_s=task["change_s"],
                    bias_change_rad=task["bias_change_rad"],
                )
            if "bias_rate_radps" in task:
                from navigation.heading_perturbation import RAMP_MODEL

                heading.update(model=RAMP_MODEL, bias_rate_radps=task["bias_rate_radps"])
            protocol = {
                k: inherited[k]
                for k in (
                    "world_min_enu_m",
                    "world_max_enu_m",
                    "body_envelope_radius_m",
                    "minimum_surface_clearance_m",
                    "tracking_budget_m",
                    "braking_reserve_m",
                )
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
                heading_bias_application=application(certificate, task["id"]),
            )
            if "heading_source" in task:
                protocol["heading_source"] = task["heading_source"]
            if "heading_shadow" in task:
                protocol["heading_shadow"] = task["heading_shadow"]
            if "position_transport" in task:
                protocol["position_transport"] = task["position_transport"]
            if task.get("bound_epoch"):
                from navigation.heading_bias_application import BOUND_MODEL

                protocol["heading_bias_application"]["model"] = BOUND_MODEL
            design = spec["physical_design"]
            plan = (
                CalibrationPlan(
                    case["start_m"],
                    design["distance_m"],
                    design["cycles"],
                    design["segment_duration_s"],
                    design["hold_s"],
                )
                if reference_factory is None
                else reference_factory(case["start_m"], design)
            )
            world = World(case, inherited)
            scene, scene_hash = world.payload(getattr(plan, "route_points", [case["start_m"]]))
            scenario = {
                "id": task["id"],
                "initial_position_m": case["start_m"],
                "initial_velocity_mps": [0.0, 0.0, 0.0],
                "start_on_ground": False,
                "waypoints_m": plan.route_points[1:]
                if reference_factory is not None
                else [case["start_m"]],
                "hold_s": design["hold_s"],
                "land": False,
            }
            mission = mission_factory(
                scenario,
                world,
                {"calibration": design},
                protocol,
                scene,
                scene_hash,
                ContinuousAudit(world),
            )
            cutoff = IndependentTrialCutoff(base["probe_gates"])
            try:
                run_scenario(
                    task["id"],
                    output_root=folder / "flight",
                    estimated=True,
                    mission=mission,
                    measurement_noise=noise,
                    on_sample=cutoff,
                )
                result["physical_exception"] = None
            except Exception as error:
                result["physical_exception"] = repr(error)
                (folder / "physical-exception.txt").write_text(
                    traceback.format_exc(), encoding="utf-8"
                )
            paths = list((folder / "flight").glob("estimated-nav-*/manifest.json"))
            if len(paths) != 1:
                raise ValueError("Expected exactly one physical attempt")
            path = paths[0]
            manifest = json.loads(path.read_text())
            result.update(physical_manifest=str(path), independent_numeric_cutoff=cutoff.violation)
            # The generic audit must report only the expected runner_status failure
            # for injected refusal; all physical and estimation gates still apply.
            physical = audit_probe(path.parent, manifest, plan, base)
            refusing = "change_s" in task or "refusal_s" in task
            expected_failures = ["runner_status"] if refusing else []
            covariance = covariance_audit(path.parent, True, certificate)
            result.update(
                physical_audit=physical,
                covariance_audit=covariance,
                terminal=manifest["heading_bias_application_terminal"],
                physical_files_sha256={
                    p.name: digest(p) for p in path.parent.iterdir() if p.is_file()
                },
            )
            passed = (
                physical["failures"] == expected_failures
                and covariance["passed"]
                and cutoff.violation is None
            )
            if not refusing:
                passed = passed and result["terminal"]["estimator_status"] == "READY"
                if not task.get("drift_characterization"):
                    passed = passed and physical["maximum_attitude_estimation_rms_deg"] <= 0.08
            result["status"] = "PREFIX_PASS_PENDING_REFUSAL_AUDIT" if passed else "CASE_FAIL"
        except Exception as error:
            result.update(status="CASE_ERROR", error=repr(error))
            (folder / "exception.txt").write_text(traceback.format_exc(), encoding="utf-8")
    save(folder / "result.json", result)
    return result


def run(output_root):
    spec = json.loads(SPEC.read_text())
    for name, expected in spec["dependencies"].items():
        if digest(ROOT / name) != expected:
            raise ValueError("Prerequisite changed: " + name)
    old_spec = json.loads((ROOT / "configs/autonomy/heading_bias_application_v1.json").read_text())
    certificate = certificates(old_spec)["positive"]
    folder = output_root / ("failure-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    paths = [
        p
        for name in ("core", "controllers", "simulation", "estimation", "navigation", "tools")
        for p in (ROOT / name).rglob("*.py")
    ]
    paths += list((ROOT / "configs").rglob("*.json")) + list((ROOT / "configs").rglob("*.yaml"))
    paths += [
        ROOT / "tests/unit/test_heading_bias_application.py",
        ROOT / "tests/unit/test_heading_bias_failure.py",
        ROOT / "docs/navigation/heading_bias_failure_protocol.md",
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
        "preflight": preflight_checks(certificate, spec),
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
    for task in spec["tasks"]:
        row = rows[task["id"]]
        if row["status"] == "PREFIX_PASS_PENDING_REFUSAL_AUDIT":
            if "change_s" in task and rows["nominal"]["status"] == "CASE_PASS":
                row["refusal_audit"] = refusal_audit(
                    Path(row["physical_manifest"]).parent,
                    json.loads(Path(row["physical_manifest"]).read_text()),
                    task,
                    Path(rows["nominal"]["physical_manifest"]).parent,
                )
                row["status"] = "CASE_PASS" if row["refusal_audit"]["passed"] else "CASE_FAIL"
            elif "change_s" not in task:
                row["status"] = "CASE_PASS"
            else:
                row["status"] = "CASE_FAIL"
            save(folder / task["id"] / "result.json", row)
    result["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
    result["physical_trial_count"] = sum(r["physical_trial_count"] for r in result["results"])
    passed = (
        len(rows) == 3
        and result["physical_trial_count"] == 3
        and result["source_unchanged"]
        and all(r["passed"] for r in result["preflight"])
        and all(r["status"] == "CASE_PASS" for r in result["results"])
    )
    result["status"] = "PRIOR_HEADING_FAILURE_PASS" if passed else "PRIOR_HEADING_FAILURE_FAIL"
    save(path, result)
    print(result["status"], flush=True)
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
