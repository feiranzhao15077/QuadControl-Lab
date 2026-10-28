"""Freeze and run offline sensor-only heading identifiability development."""

import argparse
import hashlib
import json
import uuid
import zipfile
from pathlib import Path

import numpy as np

from core.state import quaternion_from_euler_zyx, rotation_from_quaternion
from estimation.navigation.filter import propagate, wrap
from navigation.heading_observability import SensorSample, identify, load_sensors

ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "configs/autonomy/heading_observability_v1.json"
FROZEN = [
    "navigation/heading_observability.py",
    "tools/study_heading_observability.py",
    "tests/unit/test_heading_observability.py",
    "configs/autonomy/heading_observability_v1.json",
    "docs/navigation/heading_observability_protocol.md",
    "estimation/navigation/filter.py",
    "estimation/navigation/noise_covariance.py",
    "core/state/quaternion.py",
    "core/state/__init__.py",
    "results/autonomy/heading_development_summary.json",
    "configs/autonomy/heading_development_v1.json",
    "configs/autonomy/position_recovery_v1.json",
    "configs/autonomy/sensor_noise_v1.json",
    "configs/quad_params.yaml",
    "core/state/state.py",
    "core/state/errors.py",
    "requirements-autonomy.lock.txt",
]


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def analytic_fixture(spec, *, amplitude, seed, noise=True, mode="horizontal"):
    """Sensor algebra fixture, not quadrotor dynamics or a feasible flight path."""
    fixture, cfg = spec["fixtures"], spec["calibration"]
    rng = np.random.Generator(np.random.PCG64(seed))
    dt, gravity = fixture["interval_s"], cfg["gravity_mps2"]
    yaw, bias = fixture["true_initial_yaw_rad"], fixture["bias_rad"]
    q = quaternion_from_euler_zyx(0.0, 0.0, yaw)
    p, v, records = np.zeros(3), np.zeros(3), []
    for index in range(round(fixture["duration_s"] / dt) + 1):
        t = index * dt
        acceleration, omega = np.zeros(3), np.zeros(3)
        if mode == "horizontal":
            acceleration[:2] = amplitude * np.sin(
                np.array(fixture["angular_frequencies_radps"]) * (t - dt / 2)
            )
        elif mode == "vertical":
            acceleration[2] = amplitude * np.sin(t - dt / 2)
        elif mode == "yaw":
            omega[2] = 0.1
        elif mode != "static":
            raise ValueError(mode)
        force = rotation_from_quaternion(q).T @ (acceleration + np.array([0.0, 0.0, gravity]))
        if index:
            p, v, q, _ = propagate(p, v, q, force, omega, dt, gravity)
        else:
            force = np.array([0.0, 0.0, gravity])
        measured_force, measured_omega = force.copy(), omega.copy()
        if noise:
            measured_force += rng.normal(0.0, cfg["accel_density"] / np.sqrt(dt), 3)
            measured_omega += rng.normal(0.0, cfg["gyro_density"] / np.sqrt(dt), 3)
        position, heading = None, None
        if index % round(cfg["sample_period_s"] / dt) == 0:
            position = p + (rng.normal(0.0, cfg["position_std_m"], 3) if noise else 0.0)
            heading = wrap(
                yaw
                + (0.1 * t if mode == "yaw" else 0.0)
                + bias
                + (rng.normal(0.0, fixture["injected_heading_std_rad"]) if noise else 0.0)
            )
        records.append(
            SensorSample(
                t,
                tuple(measured_force),
                tuple(measured_force * dt) if index else None,
                tuple(measured_omega * dt) if index else None,
                dt if index else 0.0,
                tuple(position) if position is not None else None,
                heading,
            )
        )
    return tuple(records)


def run(baseline, output_root):
    spec = json.loads(SPEC.read_text(encoding="utf-8"))
    if json.loads((baseline / "manifest.json").read_text())["status"] != "PASS":
        raise ValueError("Baseline campaign was not accepted")
    folder = output_root / ("study-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    frozen = {name: digest(ROOT / name) for name in FROZEN}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in FROZEN:
            archive.write(ROOT / name, name)
    manifest = {
        "status": "RUNNING",
        "protocol": spec,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "baseline_manifest_sha256": digest(baseline / "manifest.json"),
        "numpy_version": np.__version__,
        "baseline_root": str(baseline),
        "fixtures": [],
        "cases": [],
    }
    target = folder / "manifest.json"

    def save():
        target.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    save()
    print(folder, flush=True)
    cfg, fixtures = spec["calibration"], spec["fixtures"]
    try:
        for strength, amplitude in fixtures["horizontal_acceleration_amplitudes_mps2"].items():
            for seed in fixtures["seeds"]:
                samples = analytic_fixture(spec, amplitude=amplitude, seed=seed)
                result = identify(samples, cfg, duration_s=fixtures["duration_s"])
                result.update(strength=strength, seed=seed, label=fixtures["label"])
                result["audit_only_injected_bias_rad"] = fixtures["bias_rad"]
                result["audit_only_standardized_error"] = (
                    result["bias_rad"] - fixtures["bias_rad"]
                ) / result["local_std_rad"]
                manifest["fixtures"].append(result)
                save()
            print("fixture", strength, "complete", flush=True)
        for case in spec["cases"]:
            paths = list((baseline / case).rglob("estimation.jsonl"))
            if len(paths) != 1:
                raise ValueError(f"Ambiguous input: {case}")
            estimation, position = paths[0], paths[0].parent / "backup-position.jsonl"
            source = {
                "estimation.jsonl": digest(estimation),
                "backup-position.jsonl": digest(position),
            }
            samples = load_sensors(estimation, position)
            results = []
            for duration in (spec["prefix_duration_s"], samples[-1].time_s):
                results.append(identify(samples, cfg, duration_s=duration))
            manifest["cases"].append(
                {
                    "id": case,
                    "sensor_inputs_sha256": source,
                    "input_folder": str(estimation.parent),
                    "windows": results,
                }
            )
            save()
            print(case, [(x["status"], x["local_std_rad"]) for x in results], flush=True)
        # Only after every sensor-only result exists, compare to declared injections.
        injections = json.loads((ROOT / "configs/autonomy/heading_development_v1.json").read_text())
        for case in manifest["cases"]:
            task = next(x for x in injections["tasks"] if x["id"] == case["id"])
            bias = injections["profiles"][task["profile"]]["bias_rad"]
            for result in case["windows"]:
                result["audit_only_injected_bias_rad"] = bias
                result["audit_only_error_rad"] = (
                    result["bias_rad"] - bias if result["bias_rad"] is not None else None
                )
        checks = fixtures["validation"]
        validation = []
        for strength in ("weak", "strong"):
            group = [x for x in manifest["fixtures"] if x["strength"] == strength]
            z = np.array([x["audit_only_standardized_error"] for x in group])
            passes = sum(x["status"] == "SUFFICIENT_LOCAL_INFORMATION" for x in group)
            passed = (
                abs(float(z.mean())) <= checks["maximum_abs_mean_standardized_error"]
                and float(np.sqrt(np.mean(z * z))) <= checks["maximum_rms_standardized_error"]
            )
            passed &= (
                passes >= checks["minimum_strong_precision_passes"]
                if strength == "strong"
                else passes <= checks["maximum_weak_precision_passes"]
            )
            validation.append(
                {
                    "strength": strength,
                    "mean_standardized_error": float(z.mean()),
                    "rms_standardized_error": float(np.sqrt(np.mean(z * z))),
                    "precision_passes": passes,
                    "passed": bool(passed),
                }
            )
        manifest["fixture_validation"] = validation
        manifest["repeat_identical"] = (
            manifest["cases"][2]["windows"] == manifest["cases"][5]["windows"]
        )
        manifest["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in FROZEN}
        manifest["status"] = (
            "OFFLINE_STUDY_PASS"
            if (
                all(x["passed"] for x in validation)
                and manifest["repeat_identical"]
                and manifest["source_unchanged"]
            )
            else "OFFLINE_STUDY_FAIL"
        )
    except Exception as error:
        manifest["status"], manifest["error"] = "OFFLINE_STUDY_ERROR", repr(error)
        save()
        raise
    save()
    print(manifest["status"], flush=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline-root", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run(args.baseline_root, args.output_root)
