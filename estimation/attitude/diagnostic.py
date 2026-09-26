"""Owned, read-only snapshots of an attitude estimator's executed operations."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Literal

import numpy as np

__all__ = ["AttitudeEstimatorDiagnosticSnapshot"]

EstimatorEventKind = Literal["INITIALIZE", "UPDATE"]
GateReason = Literal["INITIALIZATION_NORM_ACCEPTED", "APPLIED", "SKIPPED_NORM_GATE"]


def _owned_vector(value: np.ndarray | None, size: int, name: str) -> np.ndarray | None:
    if value is None:
        return None
    array = np.asarray(value, dtype=float)
    if array.shape != (size,) or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must be a finite {size}-vector")
    # A bytes owner prevents setflags(write=True) even on a returned view.
    return np.frombuffer(array.tobytes(), dtype=float)


@dataclass(frozen=True, slots=True)
class AttitudeEstimatorDiagnosticSnapshot:
    """One successful executed estimator event; no plant truth is stored here.

    ``sample_index`` is bound by the experiment from SensorContext after the
    estimator returns. The estimator only knows the authoritative IMU timestamp.
    A failed estimator call leaves its previous successful snapshot unchanged.
    """

    timestamp: float
    sample_index: int | None
    event_kind: EstimatorEventKind
    specific_force_body_mps2: np.ndarray
    angular_velocity_body_radps: np.ndarray
    specific_force_norm: float
    correction_gate_pass: bool | None
    gate_reason: GateReason
    dt_s: float | None
    corrected_gyro_body_radps: np.ndarray
    q_pred_wb: np.ndarray | None
    predicted_up_body: np.ndarray | None
    measured_specific_force_direction_body: np.ndarray | None
    alignment_error_body: np.ndarray | None
    correction_fraction: float | None
    delta_q_body: np.ndarray | None
    q_after_correction_wb: np.ndarray

    def __post_init__(self) -> None:
        if not isfinite(self.timestamp) or self.timestamp < 0.0:
            raise ValueError("diagnostic timestamp must be finite and non-negative")
        if self.sample_index is not None and (
            type(self.sample_index) is not int or self.sample_index < 0
        ):
            raise ValueError("sample_index must be a non-negative integer")
        if self.event_kind not in ("INITIALIZE", "UPDATE"):
            raise ValueError("only successful estimator events have a snapshot")
        for name, size in (
            ("specific_force_body_mps2", 3),
            ("angular_velocity_body_radps", 3),
            ("corrected_gyro_body_radps", 3),
            ("q_pred_wb", 4),
            ("predicted_up_body", 3),
            ("measured_specific_force_direction_body", 3),
            ("alignment_error_body", 3),
            ("delta_q_body", 4),
            ("q_after_correction_wb", 4),
        ):
            object.__setattr__(self, name, _owned_vector(getattr(self, name), size, name))
        if not isfinite(self.specific_force_norm) or self.specific_force_norm <= 0.0:
            raise ValueError("specific_force_norm must be finite and positive")
        if self.event_kind == "INITIALIZE":
            if (
                self.gate_reason != "INITIALIZATION_NORM_ACCEPTED"
                or self.correction_gate_pass is not None
            ):
                raise ValueError("initialization has no correction gate")
            if any(
                getattr(self, name) is not None
                for name in (
                    "dt_s", "q_pred_wb", "predicted_up_body",
                    "measured_specific_force_direction_body", "alignment_error_body",
                    "correction_fraction", "delta_q_body",
                )
            ):
                raise ValueError("initialization cannot contain prediction/correction values")
        elif self.dt_s is None or not isfinite(self.dt_s) or self.dt_s <= 0.0:
            raise ValueError("update requires a positive finite dt_s")
        elif self.correction_gate_pass:
            if self.gate_reason != "APPLIED" or any(
                getattr(self, name) is None
                for name in (
                    "q_pred_wb", "predicted_up_body",
                    "measured_specific_force_direction_body", "alignment_error_body",
                    "correction_fraction", "delta_q_body",
                )
            ):
                raise ValueError("applied correction requires its actual intermediate values")
        elif self.correction_gate_pass is False:
            if self.gate_reason != "SKIPPED_NORM_GATE" or self.q_pred_wb is None:
                raise ValueError("skipped correction requires the predicted quaternion")
            if any(
                getattr(self, name) is not None
                for name in (
                    "predicted_up_body", "measured_specific_force_direction_body",
                    "alignment_error_body", "correction_fraction",
                )
            ):
                raise ValueError("skipped correction cannot record unexecuted intermediates")
            if self.delta_q_body is None or not np.array_equal(
                self.delta_q_body, np.array([1.0, 0.0, 0.0, 0.0])
            ):
                raise ValueError("skipped correction uses the equivalent identity increment")
        else:
            raise ValueError("update requires a correction gate result")
