"""Frozen Phase 6-6-2a metrics computed from full-rate experiment artifacts."""

from __future__ import annotations

import csv
import json
from math import acos, degrees, isfinite
from pathlib import Path
from typing import Any, Literal

import numpy as np
from numpy.typing import ArrayLike, NDArray

SETTLING_TOLERANCE_RAD = float(np.deg2rad(0.5))

_NUMERIC_COLUMNS = (
    "state_time_s",
    "position_x_world_m",
    "position_y_world_m",
    "position_z_world_m",
    "velocity_x_world_mps",
    "velocity_y_world_mps",
    "velocity_z_world_mps",
    "quaternion_w",
    "quaternion_x",
    "quaternion_y",
    "quaternion_z",
    "reference_quaternion_w",
    "reference_quaternion_x",
    "reference_quaternion_y",
    "reference_quaternion_z",
    "angular_velocity_x_body_radps",
    "angular_velocity_y_body_radps",
    "angular_velocity_z_body_radps",
    "quaternion_norm_error_before",
)


def quaternion_geodesic_error_rad(
    reference_quaternion: ArrayLike,
    quaternion: ArrayLike,
) -> float:
    """Return ``2 acos(clamp(abs(dot(q_ref, q)), 0, 1))`` in radians."""
    reference = np.asarray(reference_quaternion, dtype=float)
    current = np.asarray(quaternion, dtype=float)
    if reference.shape != (4,) or current.shape != (4,):
        raise ValueError("quaternion inputs must each have shape (4,)")
    if not np.all(np.isfinite(reference)) or not np.all(np.isfinite(current)):
        raise ValueError("quaternion inputs must be finite")
    dot = float(np.dot(reference, current))
    return 2.0 * acos(float(np.clip(abs(dot), 0.0, 1.0)))


def continuous_settling_time_s(
    times_s: ArrayLike,
    errors_rad: ArrayLike,
    *,
    tolerance_rad: float = SETTLING_TOLERANCE_RAD,
) -> tuple[float | None, bool]:
    """Find the first sample within tolerance continuously through experiment end.

    A return value of ``(None, True)`` means no such sample exists in the recorded
    window. The function never substitutes the experiment duration for a missing
    settling time.
    """
    times = np.asarray(times_s, dtype=float)
    errors = np.asarray(errors_rad, dtype=float)
    if times.ndim != 1 or errors.ndim != 1 or times.shape != errors.shape:
        raise ValueError("times_s and errors_rad must be equal-length one-dimensional data")
    if times.size == 0:
        raise ValueError("settling metric requires at least one full-rate sample")
    if not np.all(np.isfinite(times)) or not np.all(np.isfinite(errors)):
        raise ValueError("settling metric inputs must be finite")
    if not isfinite(tolerance_rad) or tolerance_rad <= 0.0:
        raise ValueError("tolerance_rad must be finite and positive")
    if np.any(np.diff(times) <= 0.0):
        raise ValueError("times_s must be strictly increasing")

    violations = np.flatnonzero(errors > tolerance_rad)
    if violations.size == 0:
        return float(times[0]), False
    candidate = int(violations[-1]) + 1
    if candidate >= times.size:
        return None, True
    return float(times[candidate]), False


def _vector(row: dict[str, str], names: tuple[str, ...]) -> NDArray[np.float64]:
    return np.array([float(row[name]) for name in names], dtype=float)


def _read_timeseries(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError("full-rate timeseries.csv must not be empty")
    return rows


def compute_attitude_metrics(
    *,
    timeseries_csv: Path,
    events_json: Path,
    mode: Literal["hover", "attitude_step"],
    initial_position_world_m: ArrayLike,
) -> dict[str, Any]:
    """Compute frozen metrics from ``timeseries.csv`` and event counts from JSON."""
    rows = _read_timeseries(timeseries_csv)
    initial_position = np.asarray(initial_position_world_m, dtype=float)
    if initial_position.shape != (3,) or not np.all(np.isfinite(initial_position)):
        raise ValueError("initial_position_world_m must be a finite three-vector")

    times = np.array([float(row["state_time_s"]) for row in rows], dtype=float)
    attitude_error_values: list[float] = []
    for row in rows:
        attitude_error_values.append(
            quaternion_geodesic_error_rad(
                _vector(
                    row,
                    (
                        "reference_quaternion_w",
                        "reference_quaternion_x",
                        "reference_quaternion_y",
                        "reference_quaternion_z",
                    ),
                ),
                _vector(
                    row,
                    ("quaternion_w", "quaternion_x", "quaternion_y", "quaternion_z"),
                ),
            )
        )
    attitude_errors = np.asarray(attitude_error_values, dtype=np.float64)
    body_rates = np.array(
        [
            np.linalg.norm(
                _vector(
                    row,
                    (
                        "angular_velocity_x_body_radps",
                        "angular_velocity_y_body_radps",
                        "angular_velocity_z_body_radps",
                    ),
                )
            )
            for row in rows
        ],
        dtype=float,
    )
    positions = np.array(
        [
            _vector(
                row,
                (
                    "position_x_world_m",
                    "position_y_world_m",
                    "position_z_world_m",
                ),
            )
            for row in rows
        ],
        dtype=float,
    )
    horizontal_displacement = np.linalg.norm(
        positions[:, :2] - initial_position[:2], axis=1
    )
    settling_time, not_settled = continuous_settling_time_s(times, attitude_errors)

    events = json.loads(events_json.read_text(encoding="utf-8"))
    allocation_failure_count = sum(
        event["allocation"]["kind"] == "AllocationFailure"
        for event in events["actuators"]
    )
    motor_limiting_count = sum(
        bool(event["motor_state_limited"]) for event in events["plant"]
    )
    non_finite = any(
        not isfinite(float(row[column]))
        for row in rows
        for column in _NUMERIC_COLUMNS
    )

    summary: dict[str, Any] = {
        "full_rate_sample_count": len(rows),
        "final_attitude_geodesic_error_rad": float(attitude_errors[-1]),
        "final_attitude_geodesic_error_deg": degrees(float(attitude_errors[-1])),
        "max_body_rate_norm_radps": float(np.max(body_rates)),
        "max_horizontal_displacement_m": float(np.max(horizontal_displacement)),
        "allocation_failure_count": allocation_failure_count,
        "motor_state_limiting_count": motor_limiting_count,
        "max_pre_normalization_quaternion_norm_error": max(
            float(row["quaternion_norm_error_before"]) for row in rows
        ),
        "settling_tolerance_deg": degrees(SETTLING_TOLERANCE_RAD),
        "settling_time_s": settling_time,
        "not_settled_within_window": not_settled,
        "non_finite_values_observed": non_finite,
    }
    if mode == "hover":
        summary.update(
            {
                "max_attitude_geodesic_error_rad": float(np.max(attitude_errors)),
                "max_attitude_geodesic_error_deg": degrees(
                    float(np.max(attitude_errors))
                ),
                "final_body_rate_norm_radps": float(body_rates[-1]),
                "max_altitude_deviation_m": float(
                    np.max(np.abs(positions[:, 2] - initial_position[2]))
                ),
            }
        )
    elif mode == "attitude_step":
        summary.update(
            {
                "peak_attitude_geodesic_error_rad": float(np.max(attitude_errors)),
                "peak_attitude_geodesic_error_deg": degrees(
                    float(np.max(attitude_errors))
                ),
                "max_altitude_loss_m": float(
                    max(0.0, initial_position[2] - float(np.min(positions[:, 2])))
                ),
            }
        )
    else:  # pragma: no cover - Literal guard for untyped callers
        raise ValueError(f"unsupported metric mode: {mode!r}")
    return summary
