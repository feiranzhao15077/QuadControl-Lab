"""Data-only simulated position/heading aids. No truth state or velocity field."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from core.contracts.measurement import ImuMeasurement


def timestamp(value: float) -> float:
    if isinstance(value, bool) or not math.isfinite(value) or value < 0:
        raise ValueError("Measurement timestamp must be finite and non-negative")
    return float(value)


@dataclass(frozen=True, slots=True)
class PositionFix:
    time_s: float
    position_enu_m: np.ndarray
    source: str = "SIMULATED_POSITION_FIX"

    def __post_init__(self):
        object.__setattr__(self, "time_s", timestamp(self.time_s))
        vector = np.asarray(self.position_enu_m, dtype=float)
        if vector.shape != (3,) or not np.all(np.isfinite(vector)):
            raise ValueError("Position fix must be a finite ENU three-vector")
        object.__setattr__(self, "position_enu_m", np.frombuffer(vector.tobytes(), dtype=float))


@dataclass(frozen=True, slots=True)
class HeadingFix:
    time_s: float
    yaw_rad: float
    source: str = "SIMULATED_HEADING_FIX"
    sensor_epoch: str | None = None

    def __post_init__(self):
        object.__setattr__(self, "time_s", timestamp(self.time_s))
        if not math.isfinite(self.yaw_rad):
            raise ValueError("Heading fix must be finite")
        if self.sensor_epoch is not None and (
            not isinstance(self.sensor_epoch, str) or not self.sensor_epoch.strip()
        ):
            raise ValueError("Heading sensor epoch must be a nonempty string or None")


@dataclass(frozen=True, slots=True)
class NavigationMeasurements:
    imu: ImuMeasurement
    position: PositionFix | None = None
    heading: HeadingFix | None = None
    integrated_dt_s: float = 0.0
    delta_velocity_body_mps: np.ndarray | None = None
    delta_angle_body_rad: np.ndarray | None = None

    def __post_init__(self):
        if not isinstance(self.imu, ImuMeasurement):
            raise TypeError("Navigation measurements require an IMU sample")
        if self.position is not None and not isinstance(self.position, PositionFix):
            raise TypeError("Expected a PositionFix")
        if self.heading is not None and not isinstance(self.heading, HeadingFix):
            raise TypeError("Expected a HeadingFix")
        timestamp(self.integrated_dt_s)
        for name in ("delta_velocity_body_mps", "delta_angle_body_rad"):
            value = getattr(self, name)
            if value is None:
                if self.integrated_dt_s > 0:
                    raise ValueError("Integrated IMU interval requires both delta vectors")
                continue
            vector = np.asarray(value, dtype=float)
            if vector.shape != (3,) or not np.all(np.isfinite(vector)) or self.integrated_dt_s <= 0:
                raise ValueError(
                    "Integrated IMU deltas require a positive interval and finite three-vectors"
                )
            object.__setattr__(self, name, np.frombuffer(vector.tobytes(), dtype=float))
