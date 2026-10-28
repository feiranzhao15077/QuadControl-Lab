"""Frozen full-rate extension; retains the original 1 Hz study and gates."""

import argparse
import json
import uuid
import zipfile
from pathlib import Path

import numpy as np

from navigation.heading_observability import load_sensors
from navigation.heading_observability_fullrate import identify_fullrate
from tools.study_heading_observability import FROZEN, ROOT, analytic_fixture, digest

SPEC = ROOT / "configs/autonomy/heading_observability_fullrate_v1.json"
FILES = [
    *FROZEN,
    "navigation/heading_observability_fullrate.py",
    "tools/study_heading_observability_fullrate.py",
    "tests/unit/test_heading_observability_fullrate.py",
    "configs/autonomy/heading_observability_fullrate_v1.json",
    "docs/navigation/heading_observability_fullrate_protocol.md",
    "results/autonomy/heading_observability_1hz_summary.json",
]


def run(baseline, output_root):
    spec = json.loads(SPEC.read_text(encoding="utf-8"))
    if json.loads((baseline / "manifest.json").read_text())["status"] != "PASS":
        raise ValueError("Baseline not accepted")
    folder = output_root / ("study-" + uuid.uuid4().hex)
    folder.mkdir(parents=True)
    frozen = {name: digest(ROOT / name) for name in FILES}
    with zipfile.ZipFile(folder / "source.zip", "x", zipfile.ZIP_DEFLATED) as archive:
        for name in FILES:
            archive.write(ROOT / name, name)
    manifest = {
        "status": "RUNNING",
        "protocol": spec,
        "source_sha256": frozen,
        "source_archive_sha256": digest(folder / "source.zip"),
        "baseline_manifest_sha256": digest(baseline / "manifest.json"),
        "baseline_root": str(baseline),
        "numpy_version": np.__version__,
        "fixtures": [],
        "cases": [],
    }
    target = folder / "manifest.json"

    def save():
        target.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    save()
    print(folder, flush=True)
    try:
        cfg, fixtures = spec["calibration"], spec["fixtures"]
        for strength, amplitude in fixtures["horizontal_acceleration_amplitudes_mps2"].items():
            for seed in fixtures["seeds"]:
                samples = analytic_fixture(spec, amplitude=amplitude, seed=seed)
                result = identify_fullrate(samples, cfg, duration_s=fixtures["duration_s"])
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
                raise ValueError(f"Ambiguous input {case}")
            estimation, position = paths[0], paths[0].parent / "backup-position.jsonl"
            samples = load_sensors(estimation, position)
            windows = [
                identify_fullrate(samples, cfg, duration_s=duration)
                for duration in (spec["prefix_duration_s"], samples[-1].time_s)
            ]
            manifest["cases"].append(
                {
                    "id": case,
                    "input_folder": str(estimation.parent),
                    "sensor_inputs_sha256": {
                        "estimation.jsonl": digest(estimation),
                        "backup-position.jsonl": digest(position),
                    },
                    "windows": windows,
                }
            )
            save()
            print(case, [(x["status"], x["local_std_rad"]) for x in windows], flush=True)
        injections = json.loads((ROOT / "configs/autonomy/heading_development_v1.json").read_text())
        for case in manifest["cases"]:
            task = next(x for x in injections["tasks"] if x["id"] == case["id"])
            bias = injections["profiles"][task["profile"]]["bias_rad"]
            for result in case["windows"]:
                result["audit_only_injected_bias_rad"] = bias
                result["audit_only_error_rad"] = (
                    result["bias_rad"] - bias if result["bias_rad"] is not None else None
                )
        checks, validation = fixtures["validation"], []
        for strength in ("weak", "strong"):
            group = [x for x in manifest["fixtures"] if x["strength"] == strength]
            z = np.array([x["audit_only_standardized_error"] for x in group])
            passes = sum(x["status"] == "SUFFICIENT_LOCAL_INFORMATION" for x in group)
            passed = (
                abs(float(z.mean())) <= checks["maximum_abs_mean_standardized_error"]
                and float(np.sqrt(np.mean(z * z))) <= checks["maximum_rms_standardized_error"]
            )
            if strength == "strong":
                passed &= passes >= checks["minimum_strong_precision_passes"]
            else:
                passed &= passes <= checks["maximum_weak_precision_passes"]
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
        manifest["source_unchanged"] = frozen == {name: digest(ROOT / name) for name in FILES}
        passed = (
            all(x["passed"] for x in validation)
            and manifest["repeat_identical"]
            and manifest["source_unchanged"]
        )
        manifest["status"] = (
            "OFFLINE_FULLRATE_METHOD_PASS" if passed else "OFFLINE_FULLRATE_METHOD_FAIL"
        )
        manifest["flight_precision_ready"] = all(
            x["windows"][-1]["status"] == "SUFFICIENT_LOCAL_INFORMATION" for x in manifest["cases"]
        )
    except Exception as error:
        manifest["status"], manifest["error"] = "OFFLINE_STUDY_ERROR", repr(error)
        save()
        raise
    save()
    print(
        manifest["status"], "flight_precision_ready", manifest["flight_precision_ready"], flush=True
    )
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline-root", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run(args.baseline_root, args.output_root)
