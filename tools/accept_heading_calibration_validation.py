"""Three frozen independent-seed physical trials, signed and zero controls."""

import argparse
import concurrent.futures
import contextlib
import copy
import json
import traceback
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT, run_scenario
from navigation.heading_calibration_design import CalibrationPlan, geometry_bound
from navigation.heading_calibration_endurance import IndependentTrialCutoff, load_primary_sensors
from navigation.heading_calibration_validation import classify_offset
from navigation.heading_observability_fullrate import identify_fullrate
from navigation.recovery_independent import configuration
from navigation.world import ContinuousAudit, World
from tools.accept_heading_calibration_endurance import EnduranceMission
from tools.design_heading_calibration import audit_probe, digest

SPEC = ROOT / "configs/autonomy/heading_calibration_validation_v1.json"


def save(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(path)


def run_case(task, spec, folder):
    folder = Path(folder)
    folder.mkdir()
    result = {"id": task["id"], "status": "STARTED", "physical_trial_count": 0}
    target, progress = folder / "result.json", folder / "progress.json"
    save(target, result)
    with (folder / "run.log").open("x", encoding="utf-8") as log, contextlib.redirect_stdout(log):
        try:
            _, _, inherited, case, _ = configuration(spec["base_case_id"])
            world = World(case, inherited)
            base = json.loads(
                (ROOT / "configs/autonomy/heading_calibration_endurance_v1.json").read_text()
            )
            cfg = json.loads(
                (ROOT / "configs/autonomy/heading_observability_fullrate_v1.json").read_text()
            )["calibration"]
            design = spec["physical_design"]
            plan = CalibrationPlan(
                case["start_m"],
                design["distance_m"],
                design["cycles"],
                design["segment_duration_s"],
                design["hold_s"],
            )
            result["geometry"] = geometry_bound(plan, world)
            if not result["geometry"]["known_map_envelope_free"]:
                raise ValueError("Known-map envelope rejected")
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
            heading, noise = (
                copy.deepcopy(base["heading_perturbation"]),
                copy.deepcopy(base["measurement_noise"]),
            )
            heading.update(seed=task["heading_seed"], bias_rad=task["bias_rad"])
            noise["seed"] = task["noise_seed"]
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
            next_report_s = 0.0

            def committed(sample):
                nonlocal next_report_s
                cutoff(sample)
                if sample.sim_time_s >= next_report_s:
                    save(
                        progress,
                        {"phase": "PHYSICAL", "time_s": sample.sim_time_s, "target_s": plan.time},
                    )
                    next_report_s = sample.sim_time_s + 5.0

            result["physical_trial_count"] = 1
            save(target, result)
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
            flight = json.loads(flight_path.read_text())
            result.update(
                physical_manifest=str(flight_path),
                physical_exception=error,
                independent_numeric_cutoff=cutoff.violation,
            )
            save(progress, {"phase": "AUDIT", "time_s": flight["sample_count"] * 0.001})
            result["physical_audit"] = audit_probe(flight_path.parent, flight, plan, base)
            result["physical_audit"]["scope"] = (
                "FULL_LENGTH_INDEPENDENT_SEED_SIGNED_ZERO_KNOWN_MAP_DEVELOPMENT"
            )
            save(target, result)
            save(progress, {"phase": "IDENTIFY", "time_s": flight["sample_count"] * 0.001})
            samples = load_primary_sensors(flight_path.parent / "estimation.jsonl")
            complete = samples[-1].time_s >= spec["information_end_s"] - 1e-8
            fit = identify_fullrate(samples, cfg, duration_s=spec["information_end_s"])
            del samples
            # Expected sign and numerical injection are audit inputs only after fit.
            decision = classify_offset(fit, complete=complete)
            fit["audit_only_injected_bias_rad"] = task["bias_rad"]
            fit["audit_only_error_rad"] = (
                None if fit["bias_rad"] is None else fit["bias_rad"] - task["bias_rad"]
            )
            result.update(
                sensor_only_identification=fit,
                sensor_record_complete=complete,
                decision=decision,
                expected_decision=task["expected_decision"],
            )
            passed = (
                result["physical_audit"]["status"] == "PROBE_AUDIT_PASS"
                and decision == task["expected_decision"]
                and fit["audit_only_error_rad"] is not None
                and abs(fit["audit_only_error_rad"]) <= base["maximum_offline_bias_error_rad"]
            )
            result["status"] = "CASE_PASS" if passed else "CASE_FAIL"
            result["physical_files_sha256"] = {
                p.name: digest(p)
                for p in [
                    flight_path,
                    flight_path.parent / "samples.csv",
                    flight_path.parent / "estimation.jsonl",
                    flight_path.parent / "controls.jsonl",
                    flight_path.parent / "clearance.csv",
                    flight_path.parent / "world.json",
                ]
            }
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
            raise ValueError("Frozen prerequisite changed: " + name)
    folder = output_root / ("validation-" + uuid.uuid4().hex)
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
            "tools/accept_heading_calibration_validation.py",
            "tools/accept_heading_calibration_endurance.py",
            "tools/design_heading_calibration.py",
            "tests/unit/test_heading_calibration_validation.py",
            "docs/navigation/heading_calibration_validation_protocol.md",
            "results/autonomy/heading_calibration_endurance_summary.json",
            "requirements-autonomy.lock.txt",
        ]
    ]
    frozen = {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(set(paths))}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in frozen:
            archive.write(ROOT / name, name)
    manifest = {
        "status": "RUNNING",
        "protocol": spec,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "results": [],
    }
    path = folder / "manifest.json"
    save(path, manifest)
    print(folder, flush=True)
    with concurrent.futures.ProcessPoolExecutor(max_workers=3) as executor:
        futures = {
            executor.submit(run_case, task, spec, folder / task["id"]): task
            for task in spec["tasks"]
        }
        for future in concurrent.futures.as_completed(futures):
            manifest["results"].append(future.result())
            save(path, manifest)
            print(manifest["results"][-1]["id"], manifest["results"][-1]["status"], flush=True)
    order = {task["id"]: i for i, task in enumerate(spec["tasks"])}
    manifest["results"].sort(key=lambda x: order[x["id"]])
    manifest["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
    manifest["physical_trial_count"] = sum(x["physical_trial_count"] for x in manifest["results"])
    passed = (
        len(manifest["results"]) == 3
        and manifest["physical_trial_count"] == 3
        and all(x["status"] == "CASE_PASS" for x in manifest["results"])
        and manifest["source_unchanged"]
    )
    manifest["status"] = (
        "INDEPENDENT_SEED_SIGNED_ZERO_PASS" if passed else "INDEPENDENT_SEED_SIGNED_ZERO_FAIL"
    )
    save(path, manifest)
    print(manifest["status"], flush=True)
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
