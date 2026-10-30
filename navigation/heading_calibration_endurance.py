"""Offline duration/position-precision tradeoff and strict primary sensor loader."""

import json
import math

import numpy as np

from navigation.heading_observability import SensorSample
from navigation.heading_observability_fullrate import preintegrate_blocks, whiten_system


def predict_tradeoff(samples, cfg, windows, profiles):
    blocks = preintegrate_blocks(samples, max(t for _, t in windows), cfg)
    results = []
    for profile in profiles:
        calibrated = {**cfg, "position_std_m": profile["position_std_m"]}
        for cycles, end_s in windows:
            selected = [row for row in blocks if row[0].time_s <= end_s + 1e-9]
            a, _ = whiten_system(selected, np.array([1.0, 0.0, 0.0, 0.0]), calibrated)
            projected = (
                a[:, 9] - a[:, :9] @ np.linalg.lstsq(a[:, :9], a[:, 9], rcond=cfg["svd_rcond"])[0]
            )
            information = float(projected @ projected)
            observable = information > cfg["relative_information_floor"] * float(a[:, 9] @ a[:, 9])
            half = 1.96 / math.sqrt(information) if observable else None
            results.append(
                {
                    "profile": profile["id"],
                    "position_std_m": profile["position_std_m"],
                    "cycles": cycles,
                    "end_s": selected[-1][0].time_s,
                    "predicted_local_95_halfwidth_rad": half,
                    "precision_pass": observable and half <= cfg["maximum_local_95_halfwidth_rad"],
                }
            )
    return results


def select_current(results):
    candidates = [row for row in results if row["profile"] == "current" and row["precision_pass"]]
    return min(candidates, key=lambda x: x["end_s"]) if candidates else None


def load_primary_sensors(path):
    """No estimates, innovations, truth or injected bias enter the return value."""
    samples = []
    with open(path, encoding="utf-8") as stream:
        for line in stream:
            row = json.loads(line)
            t, position = float(row["time_s"]), row["position_fix"]
            if position is not None and abs(row.get("position_fix_time_s", t) - t) > 1e-9:
                raise ValueError("Primary fix does not match its IMU epoch")
            samples.append(
                SensorSample(
                    t,
                    tuple(row["imu_specific_force"]),
                    None
                    if row["delta_velocity_body_mps"] is None
                    else tuple(row["delta_velocity_body_mps"]),
                    None
                    if row["delta_angle_body_rad"] is None
                    else tuple(row["delta_angle_body_rad"]),
                    float(row["integrated_interval_s"]),
                    None if position is None else tuple(position),
                    row["heading_fix"],
                )
            )
    return tuple(samples)


class IndependentTrialCutoff:
    """Audit-only numeric cutoff after a committed physical sample.

    No control or plant handle and no replacement state/command. A violation
    stops the numerical experiment airborne; it is not a flight safety response.
    """

    def __init__(self, gates):
        self.gates = gates
        self.previous_time, self.previous_velocity = 0.0, np.zeros(3)
        self.violation = None

    def __call__(self, sample):
        t, velocity = sample.sim_time_s, np.asarray(sample.velocity_enu_mps)
        values = {
            "maximum_speed_mps": float(np.linalg.norm(velocity)),
            "maximum_airborne_acceleration_mps2": float(
                np.linalg.norm(velocity - self.previous_velocity) / (t - self.previous_time)
            ),
            "maximum_tracking_error_m": float(
                np.linalg.norm(np.asarray(sample.position_enu_m) - sample.reference_enu_m)
            ),
        }
        self.previous_time, self.previous_velocity = t, velocity
        failures = [k for k, v in values.items() if v > self.gates[k] + 1e-10]
        if failures:
            self.violation = {"committed_time_s": t, "failures": failures, "values": values}
            raise RuntimeError("INDEPENDENT_PHYSICAL_LIMIT: " + ", ".join(failures))
