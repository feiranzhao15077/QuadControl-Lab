"""Immutable sensor-measurement contracts shared across simulation layers.

The measurement contract contains data and validation only. It does not read plant
truth, generate sensor noise, reconstruct state, or call an estimator. Sensor models
and future estimators may depend on this module without making the shared contract layer
depend on ``simulation``.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

__all__ = ["ImuMeasurement"]

_VECTOR_SIZE = 3


def _validate_time_s(time_s: float) -> float:
    """Return a valid non-negative simulation timestamp."""
    if not np.isfinite(time_s) or time_s < 0.0:
        raise ValueError(f"time_s must be finite and >= 0, got {time_s!r}")
    return float(time_s)


@dataclass(frozen=True, slots=True)
class ImuMeasurement:
    """One IMU sample expressed in the frames an IMU reports.

    Both vectors use Body FLU. ``specific_force_body_mps2`` is accelerometer specific
    force, not world-frame linear acceleration. ``time_s`` is simulation time supplied
    by the caller; this contract never consults a host clock.
    """

    time_s: float
    angular_velocity_body_radps: np.ndarray
    specific_force_body_mps2: np.ndarray

    def __post_init__(self) -> None:
        for name in ("angular_velocity_body_radps", "specific_force_body_mps2"):
            array = np.asarray(getattr(self, name), dtype=float).reshape(-1)
            if array.shape != (_VECTOR_SIZE,):
                raise ValueError(f"{name} must have {_VECTOR_SIZE} components, got {array.shape}")
            if not np.all(np.isfinite(array)):
                raise ValueError(f"{name} contains a non-finite component")
            frozen = np.array(array, dtype=float, copy=True)
            frozen.setflags(write=False)
            object.__setattr__(self, name, frozen)
        object.__setattr__(self, "time_s", _validate_time_s(self.time_s))
