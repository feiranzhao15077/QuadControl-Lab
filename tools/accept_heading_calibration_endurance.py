"""Frozen duration tradeoff followed by at most one full-length physical pilot."""

import argparse
import json
import traceback
import uuid
import zipfile
from pathlib import Path

from navigation.benchmark import ROOT, run_scenario
from navigation.heading_calibration_design import (
    CalibrationPlan,
    geometry_bound,
    nominal_sensors,
    segment_duration,
)
from navigation.heading_calibration_endurance import (
    IndependentTrialCutoff,
    load_primary_sensors,
    predict_tradeoff,
    select_current,
)
from navigation.heading_observability_fullrate import identify_fullrate
from navigation.known_map import KnownMapMission
from navigation.recovery_independent import configuration
from navigation.world import ContinuousAudit, World
from tools.design_heading_calibration import audit_probe, digest

SPEC = ROOT / "configs/autonomy/heading_calibration_endurance_v1.json"


class EnduranceMission(KnownMapMission):
    def reference(self, initial_position, base):
        design = self.planning["calibration"]
        return CalibrationPlan(
            initial_position,
            design["distance_m"],
            design["cycles"],
            design["segment_duration_s"],
            design["hold_s"],
        )


def run(output_root):
    spec = json.loads(SPEC.read_text())
    folder = output_root / ("endurance-" + uuid.uuid4().hex)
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
            "tools/accept_heading_calibration_endurance.py",
            "tools/design_heading_calibration.py",
            "tests/unit/test_heading_calibration_endurance.py",
            "docs/navigation/heading_calibration_endurance_protocol.md",
            "results/autonomy/heading_calibration_design_summary.json",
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
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "physical_trial_count": 0,
    }
    path = folder / "manifest.json"

    def save():
        path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    save()
    print(folder, flush=True)
    try:
        _, _, inherited, case, _ = configuration(spec["base_case_id"])
        world = World(case, inherited)
        cfg = json.loads(
            (ROOT / "configs/autonomy/heading_observability_fullrate_v1.json").read_text()
        )["calibration"]
        duration = segment_duration(spec["distance_m"], spec["reference_limits"], 0.05)
        plan = CalibrationPlan(
            case["start_m"], spec["distance_m"], max(spec["cycles"]), duration, spec["hold_s"]
        )
        result["geometry"] = geometry_bound(plan, world)
        if not result["geometry"]["known_map_envelope_free"]:
            raise ValueError("Known-map envelope rejected")
        samples = nominal_sensors(plan, cfg, 0.005)
        windows = [(n, spec["hold_s"] + 4 * n * duration) for n in spec["cycles"]]
        result["predictions"] = predict_tradeoff(samples, cfg, windows, spec["position_profiles"])
        del samples
        selected = select_current(result["predictions"])
        result["selected"] = selected
        save()
        print("predictions", result["predictions"], flush=True)
        if selected is None:
            result["status"] = "NO_CURRENT_SENSOR_CANDIDATE"
        else:
            design = {
                "distance_m": spec["distance_m"],
                "cycles": selected["cycles"],
                "segment_duration_s": duration,
                "hold_s": spec["hold_s"],
            }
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
                reference_limit_overrides=spec["reference_limits"],
                estimator_noise_matching=inherited["estimator_noise_matching"],
                guarded_covariance=inherited["guarded_covariance"],
                heading_perturbation=spec["heading_perturbation"],
            )
            scene, scene_hash = world.payload([case["start_m"]])
            scenario = {
                "id": "heading-calibration-full-length-pilot",
                "initial_position_m": case["start_m"],
                "initial_velocity_mps": [0.0, 0.0, 0.0],
                "start_on_ground": False,
                "waypoints_m": [case["start_m"]],
                "hold_s": spec["hold_s"],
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
            result["physical_trial_count"] = 1
            result["physical_design"] = design
            save()
            print("PHYSICAL_PILOT_START", design, flush=True)
            error = None
            cutoff = IndependentTrialCutoff(spec["probe_gates"])
            try:
                run_scenario(
                    scenario["id"],
                    output_root=folder / "flight",
                    estimated=True,
                    mission=mission,
                    measurement_noise=spec["measurement_noise"],
                    on_sample=cutoff,
                )
            except Exception as exception:
                error = repr(exception)
                (folder / "physical-exception.txt").write_text(
                    traceback.format_exc(), encoding="utf-8"
                )
            trials = list((folder / "flight").glob("estimated-nav-*/manifest.json"))
            if len(trials) != 1:
                raise ValueError("Expected exactly one physical manifest")
            flight_path = trials[0]
            flight = json.loads(flight_path.read_text())
            result["physical_manifest"] = str(flight_path)
            result["physical_exception"] = error
            result["independent_numeric_cutoff"] = cutoff.violation
            actual_plan = CalibrationPlan(
                case["start_m"], design["distance_m"], design["cycles"], duration, spec["hold_s"]
            )
            result["physical_audit"] = audit_probe(flight_path.parent, flight, actual_plan, spec)
            result["physical_audit"]["scope"] = (
                "FULL_LENGTH_AIRBORNE_KNOWN_MAP_CALIBRATION_PILOT; "
                "no takeoff, landing, online correction or independent acceptance"
            )
            save()
            print("PHYSICAL_AUDIT", result["physical_audit"]["status"], flush=True)
            sensors = load_primary_sensors(flight_path.parent / "estimation.jsonl")
            result["sensor_record_complete"] = sensors[-1].time_s >= selected["end_s"] - 1e-8
            result["sensor_only_identification"] = identify_fullrate(
                sensors, cfg, duration_s=selected["end_s"]
            )
            del sensors
            # Injection metadata crosses into audit only after identification returns.
            fit = result["sensor_only_identification"]
            bias = spec["heading_perturbation"]["bias_rad"]
            fit["audit_only_injected_bias_rad"] = bias
            fit["audit_only_error_rad"] = (
                None if fit["bias_rad"] is None else fit["bias_rad"] - bias
            )
            identified = (
                result["sensor_record_complete"]
                and fit["status"] == "SUFFICIENT_LOCAL_INFORMATION"
                and abs(fit["audit_only_error_rad"]) <= spec["maximum_offline_bias_error_rad"]
            )
            result["offline_pilot_pass"] = bool(
                identified and result["physical_audit"]["status"] == "PROBE_AUDIT_PASS"
            )
            result["status"] = (
                "FULL_LENGTH_OFFLINE_PILOT_PASS"
                if result["offline_pilot_pass"]
                else "FULL_LENGTH_OFFLINE_PILOT_FAIL"
            )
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
        result["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in frozen}
        if not result["source_unchanged"]:
            result["status"] = "SOURCE_CHANGED_FAIL"
    except Exception as error:
        result["status"], result["error"] = "ENDURANCE_ERROR", repr(error)
        save()
        raise
    save()
    print(result["status"], flush=True)
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    run(parser.parse_args().output_root)
