"""Paired stationary measurement ensembles; every rejected draw remains in evidence."""

import argparse
import hashlib
import json
import uuid
from pathlib import Path

import numpy as np

from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from estimation.navigation import AidedInertialEstimator
from navigation.covariance_development import SPEC
from navigation.covariance_matching import matched_estimator
from navigation.forest import ROOT
from navigation.measurement_noise import WhiteMeasurementNoise
from visualization.journal import source_snapshot


class RecordedEstimator(AidedInertialEstimator):
    def _correct(self, residual, jacobian, variance, limit, *, kind=None):
        if kind == "position":
            s = jacobian @ self.covariance @ jacobian.T + np.eye(3) * variance
            nis = float(residual @ np.linalg.solve(s, residual))
            self.record = {
                "residual": residual.tolist(),
                "S": s.tolist(),
                "nis": nis,
                "limit": limit,
                "accepted": nis <= limit,
            }
        return super()._correct(residual, jacobian, variance, limit, kind=kind)


def run(output_root):
    spec = json.loads(SPEC.read_text())["statistical_ensemble"]
    profiles = json.loads((ROOT / "configs/autonomy/sensor_noise_v1.json").read_text())["profiles"]
    base = json.loads((ROOT / "configs/autonomy/phase3_estimated_navigation.json").read_text())[
        "estimator"
    ]
    folder = output_root / ("ensemble-" + uuid.uuid4().hex)
    folder.mkdir(parents=True, exist_ok=False)
    source = source_snapshot(ROOT, folder / "source.zip")
    results = []
    groups = {}
    dt = spec["imu_dt_s"]
    for profile in spec["profiles"]:
        for trial in range(spec["trials"]):
            seed = spec["seed_start"] + trial
            noise = {**profiles[profile], "seed": seed}
            generator = WhiteMeasurementNoise(noise, dt)
            packets, records = [], []
            for i in range(round(spec["duration_s"] / dt) + 1):
                t = i * dt
                fix = i in {0, round(spec["duration_s"] / dt)}
                nominal = NavigationMeasurements(
                    ImuMeasurement(t, np.zeros(3), np.array([0.0, 0.0, 9.80665])),
                    PositionFix(t, np.zeros(3)) if fix else None,
                    HeadingFix(t, 0.0) if fix else None,
                    dt if i else 0.0,
                    np.array([0.0, 0.0, 9.80665 * dt]) if i else None,
                    np.zeros(3) if i else None,
                )
                packet, record = generator.apply(nominal)
                packets.append(packet)
                records.append(record)
            digest = hashlib.sha256(json.dumps(records, sort_keys=True).encode()).hexdigest()
            for mode, config in (("legacy", base), ("matched", matched_estimator(base, noise))):
                estimator = RecordedEstimator(config)
                estimator.record = None
                reason = None
                for i, packet in enumerate(packets):
                    try:
                        if i:
                            estimator.update(packet)
                        else:
                            estimator.initialize(packet, stationary_prior=True)
                    except Exception as error:
                        reason = repr(error)
                        break
                row = {
                    "profile": profile,
                    "trial": trial,
                    "seed": seed,
                    "mode": mode,
                    "noise_trace_sha256": digest,
                    "initial_position_error_m": float(
                        np.linalg.norm(records[0]["position_error_m"])
                    ),
                    "initial_position_within_original_5cm_gate": bool(
                        np.linalg.norm(records[0]["position_error_m"]) <= 0.05
                    ),
                    "innovation": estimator.record,
                    "rejection": reason,
                }
                results.append(row)
        for mode in ("legacy", "matched"):
            rows = [r for r in results if r["profile"] == profile and r["mode"] == mode]
            values = [r["innovation"]["nis"] for r in rows if r["innovation"] is not None]
            groups[profile + ":" + mode] = {
                "trials": len(rows),
                "innovation_trials": len(values),
                "pre_innovation_rejections": sum(r["innovation"] is None for r in rows),
                "innovation_rejections": sum(
                    r["innovation"] is not None and not r["innovation"]["accepted"] for r in rows
                ),
                "all_trial_rejections": sum(r["rejection"] is not None for r in rows),
                "nis_mean_including_rejected_innovations": float(np.mean(values)),
                "nis_max_including_rejected_innovations": float(max(values)),
                "initial_5cm_gate_violations": sum(
                    not r["initial_position_within_original_5cm_gate"] for r in rows
                ),
            }
            assert len(rows) == spec["trials"]
        print(
            json.dumps(
                {
                    "profile": profile,
                    "groups": {k: v for k, v in groups.items() if k.startswith(profile + ":")},
                }
            ),
            flush=True,
        )
    for profile in spec["profiles"]:
        assert 2.6 < groups[profile + ":matched"]["nis_mean_including_rejected_innovations"] < 3.4
    for profile in ("high", "gps_scale"):
        assert (
            groups[profile + ":legacy"]["innovation_rejections"]
            > groups[profile + ":matched"]["innovation_rejections"]
        )
    for name, expected in source["source_sha256"].items():
        assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == expected, name
    with (folder / "trials.jsonl").open("x") as stream:
        for row in results:
            stream.write(json.dumps(row) + "\n")
    summary = {
        "status": "PASS_STATIONARY_ENSEMBLE_CHARACTERIZATION",
        "scope": spec["scope"],
        "spec": spec,
        "groups": groups,
        "source": source,
        "records": len(results),
        "rejected_draws_retained": True,
        "trials_sha256": hashlib.sha256((folder / "trials.jsonl").read_bytes()).hexdigest(),
    }
    with (folder / "manifest.json").open("x") as stream:
        json.dump(summary, stream, indent=2)
    print(
        json.dumps({"ensemble": str(folder / "manifest.json"), "status": summary["status"]}),
        flush=True,
    )
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args = parser.parse_args()
    run(args.output_root)


if __name__ == "__main__":
    main()
