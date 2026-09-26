"""Frozen Layer A inputs and offline checks; no plant or controller dependency.

Importing this module does not run the 201-event mechanism comparison. The
controlled run is an explicit caller action reserved for Phase 3.7.7b.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from hashlib import sha256
from itertools import accumulate
from math import isfinite, pi
from typing import Literal

import numpy as np

from core.contracts import ImuMeasurement
from core.state.quaternion import (
    euler_zyx_from_quaternion,
    quaternion_from_euler_zyx,
    rotate_world_to_body,
)
from estimation.attitude import AttitudeEstimatorDiagnosticSnapshot, MinimalAttitudeEstimator

CaseId = Literal["LAYER_A1_GRAVITY_CONSISTENT", "LAYER_A2_BODY_Z_DIRECTION"]
LAYER_A1_GRAVITY_CONSISTENT: CaseId = "LAYER_A1_GRAVITY_CONSISTENT"
LAYER_A2_BODY_Z_DIRECTION: CaseId = "LAYER_A2_BODY_Z_DIRECTION"
ROLL_BUDGET_NOT_APPLICABLE: Literal["ROLL_BUDGET_NOT_APPLICABLE"] = (
    "ROLL_BUDGET_NOT_APPLICABLE"
)
INSTRUMENTATION_COMMIT = "64bb6f1bd7dd0103bc03a1317dbd8d4a286bd8b1"
SCHEMA_VERSION = "phase3.7.6a.estimator.v1"
DT_S = 0.01
UPDATE_COUNT = 200
SAMPLE_COUNT = UPDATE_COUNT + 1
HORIZON_S = 2.0
ROLL_RATE_RADPS = 0.2
GRAVITY_MPS2 = 9.80665
NORM_TOLERANCE_MPS2 = 0.5
CORRECTION_GAIN_S = 3.0
SEED_METADATA = 0
_UP_WORLD = np.array([0.0, 0.0, 1.0])


@dataclass(frozen=True, slots=True)
class LayerADescriptor:
    case_id: CaseId
    instrumentation_commit: str = INSTRUMENTATION_COMMIT
    schema_version: str = SCHEMA_VERSION
    dt_s: float = DT_S
    horizon_s: float = HORIZON_S
    sample_count: int = SAMPLE_COUNT
    angular_rate_body_radps: tuple[float, float, float] = (ROLL_RATE_RADPS, 0.0, 0.0)
    gravity_mps2: float = GRAVITY_MPS2
    norm_tolerance_mps2: float = NORM_TOLERANCE_MPS2
    correction_gain_s: float = CORRECTION_GAIN_S
    seed_metadata: int = SEED_METADATA
    truth_trajectory: str = "q_wb=EulerZYX(roll=0.2*t,pitch=0,yaw=0)"
    specific_force_rule: str = ""

    def __post_init__(self) -> None:
        if self.case_id not in (
            "LAYER_A1_GRAVITY_CONSISTENT", "LAYER_A2_BODY_Z_DIRECTION"
        ):
            raise ValueError("unknown Layer A case")
        rule = (
            "g*R(q_truth)^T*e_z" if self.case_id == "LAYER_A1_GRAVITY_CONSISTENT"
            else "g*e_z"
        )
        if self.specific_force_rule and self.specific_force_rule != rule:
            raise ValueError("case and specific-force rule disagree")
        object.__setattr__(self, "specific_force_rule", rule)
        if (self.dt_s, self.horizon_s, self.sample_count) != (DT_S, HORIZON_S, SAMPLE_COUNT):
            raise ValueError("Layer A timing is frozen")
        if (self.gravity_mps2, self.norm_tolerance_mps2, self.correction_gain_s) != (
            GRAVITY_MPS2, NORM_TOLERANCE_MPS2, CORRECTION_GAIN_S
        ):
            raise ValueError("Layer A estimator configuration is frozen")
        if (
            self.instrumentation_commit != INSTRUMENTATION_COMMIT
            or self.schema_version != SCHEMA_VERSION
            or self.angular_rate_body_radps != (ROLL_RATE_RADPS, 0.0, 0.0)
            or self.seed_metadata != SEED_METADATA
            or self.truth_trajectory != "q_wb=EulerZYX(roll=0.2*t,pitch=0,yaw=0)"
        ):
            raise ValueError("Layer A identity and trajectory are frozen")

    @property
    def input_sha256(self) -> str:
        encoded = json.dumps(asdict(self), sort_keys=True, separators=(",", ":"))
        return sha256(encoded.encode("utf-8")).hexdigest()


@dataclass(frozen=True, slots=True)
class LayerASample:
    index: int
    measurement: ImuMeasurement
    truth_q_wb: np.ndarray

    def __post_init__(self) -> None:
        q = np.asarray(self.truth_q_wb, dtype=float)
        if q.shape != (4,) or not np.all(np.isfinite(q)):
            raise ValueError("truth quaternion must be finite and four-dimensional")
        object.__setattr__(self, "truth_q_wb", np.frombuffer(q.tobytes(), dtype=float))


def layer_a_sample(case_id: CaseId, index: int) -> LayerASample:
    """Build one frozen synthetic measurement; truth stays outside estimator API."""
    LayerADescriptor(case_id)  # Reject unknown cases before generating data.
    if type(index) is not int or not 0 <= index <= UPDATE_COUNT:
        raise ValueError("sample index must be an integer in [0, 200]")
    time_s = DT_S * index
    truth_q = quaternion_from_euler_zyx(ROLL_RATE_RADPS * time_s, 0.0, 0.0)
    if case_id == "LAYER_A1_GRAVITY_CONSISTENT":
        force = GRAVITY_MPS2 * rotate_world_to_body(truth_q, _UP_WORLD)
    else:
        force = np.array([0.0, 0.0, GRAVITY_MPS2])
    return LayerASample(
        index=index,
        measurement=ImuMeasurement(
            time_s=time_s,
            angular_velocity_body_radps=np.array([ROLL_RATE_RADPS, 0.0, 0.0]),
            specific_force_body_mps2=force,
        ),
        truth_q_wb=truth_q,
    )


def run_layer_a_case(
    case_id: CaseId,
) -> tuple[tuple[LayerASample, AttitudeEstimatorDiagnosticSnapshot], ...]:
    """Explicit 201-event execution entry; do not call before Phase 3.7.7b."""
    estimator = MinimalAttitudeEstimator(
        gravity_mps2=GRAVITY_MPS2,
        gravity_tolerance_mps2=NORM_TOLERANCE_MPS2,
        gravity_correction_gain_s=CORRECTION_GAIN_S,
        diagnostics_enabled=True,
    )
    records: list[tuple[LayerASample, AttitudeEstimatorDiagnosticSnapshot]] = []
    for index in range(SAMPLE_COUNT):
        sample = layer_a_sample(case_id, index)
        if index == 0:
            estimator.initialize(sample.measurement)
        else:
            estimator.update(sample.measurement)
        snapshot = estimator.diagnostic_snapshot
        if snapshot is None:
            raise RuntimeError("diagnostic snapshot missing")
        records.append((sample, snapshot))
    return tuple(records)


def check_update_formula(snapshot: AttitudeEstimatorDiagnosticSnapshot) -> bool:
    """Check actual UPDATE intermediates against the frozen correction formula."""
    if snapshot.event_kind != "UPDATE" or snapshot.correction_gate_pass is not True:
        return False
    if any(getattr(snapshot, key) is None for key in (
        "q_pred_wb", "predicted_up_body", "measured_specific_force_direction_body",
        "alignment_error_body", "correction_fraction", "delta_q_body", "dt_s"
    )):
        return False
    assert snapshot.q_pred_wb is not None
    assert snapshot.predicted_up_body is not None
    assert snapshot.measured_specific_force_direction_body is not None
    assert snapshot.alignment_error_body is not None
    assert snapshot.correction_fraction is not None
    assert snapshot.delta_q_body is not None
    assert snapshot.dt_s is not None
    force = snapshot.specific_force_body_mps2
    force_norm = float(np.linalg.norm(force))
    if (
        abs(force_norm - snapshot.specific_force_norm) > 1e-10
        or abs(force_norm - GRAVITY_MPS2) > NORM_TOLERANCE_MPS2
    ):
        return False
    measured = force / force_norm
    predicted = rotate_world_to_body(snapshot.q_pred_wb, _UP_WORLD)
    residual = np.cross(measured, predicted)
    fraction = min(1.0, CORRECTION_GAIN_S * snapshot.dt_s)
    expected_delta = np.concatenate(([1.0], 0.5 * fraction * residual))
    expected_delta /= np.linalg.norm(expected_delta)
    atol = 1e-10
    def close(left: np.ndarray, right: np.ndarray) -> bool:
        return bool(np.allclose(left, right, rtol=0.0, atol=atol))

    return (
        close(snapshot.measured_specific_force_direction_body, measured)
        and close(snapshot.predicted_up_body, predicted)
        and close(snapshot.alignment_error_body, residual)
        and abs(snapshot.correction_fraction - fraction) <= atol
        and (
            close(snapshot.delta_q_body, expected_delta)
            or close(snapshot.delta_q_body, -expected_delta)
        )
    )


@dataclass(frozen=True, slots=True)
class RollDiagnostic:
    truth_roll_rad: float
    predicted_roll_rad: float
    corrected_roll_rad: float
    correction_roll_increment_rad: float
    estimator_roll_error_rad: float


def roll_diagnostic(
    truth_q_wb: np.ndarray,
    snapshot: AttitudeEstimatorDiagnosticSnapshot,
    *,
    previous_rolls: tuple[float, float, float] | None = None,
) -> RollDiagnostic | Literal["ROLL_BUDGET_NOT_APPLICABLE"]:
    """Euler audit only for pure roll, away from wrapping and singularities."""
    if snapshot.q_pred_wb is None:
        return ROLL_BUDGET_NOT_APPLICABLE
    quaternions = (truth_q_wb, snapshot.q_pred_wb, snapshot.q_after_correction_wb)
    angles = tuple(euler_zyx_from_quaternion(q) for q in quaternions)
    if any(
        not all(isfinite(value) for value in triplet)
        or abs(triplet[1]) >= 1e-6 or abs(triplet[2]) >= 1e-6
        or abs(triplet[0]) >= pi - 1e-6
        for triplet in angles
    ):
        return ROLL_BUDGET_NOT_APPLICABLE
    rolls = tuple(triplet[0] for triplet in angles)
    if previous_rolls is not None and any(
        abs(current - previous) >= pi
        for current, previous in zip(rolls, previous_rolls, strict=True)
    ):
        return ROLL_BUDGET_NOT_APPLICABLE
    if abs(rolls[2] - rolls[1]) >= pi:
        return ROLL_BUDGET_NOT_APPLICABLE
    return RollDiagnostic(
        truth_roll_rad=rolls[0],
        predicted_roll_rad=rolls[1],
        corrected_roll_rad=rolls[2],
        correction_roll_increment_rad=rolls[2] - rolls[1],
        estimator_roll_error_rad=rolls[2] - rolls[0],
    )


@dataclass(frozen=True, slots=True)
class LayerACriterionInputs:
    initialization_identical: bool
    gyro_identical: bool
    force_norm_identical: bool
    timestamps_identical: bool
    estimator_parameters_identical: bool
    a2_formula_consistent: bool
    a2_roll_correction_increments_rad: tuple[float, ...]
    a1_terminal_attitude_error_rad: float
    a2_terminal_attitude_error_rad: float


def evaluate_layer_a_criteria(inputs: LayerACriterionInputs) -> bool:
    """Apply predeclared A1/A2 direction and >=0.01 rad terminal gap rule.

    "Sustained negative accumulation" means each cumulative sum after an
    UPDATE remains strictly negative. No result data is loaded by this rule.
    """
    values = (inputs.a1_terminal_attitude_error_rad, inputs.a2_terminal_attitude_error_rad)
    if any(not isfinite(value) or value < 0.0 for value in values):
        raise ValueError("terminal attitude errors must be finite and non-negative")
    increments = inputs.a2_roll_correction_increments_rad
    if len(increments) != UPDATE_COUNT or any(not isfinite(value) for value in increments):
        raise ValueError("A2 requires 200 finite UPDATE correction increments")
    sustained_negative = all(total < 0.0 for total in accumulate(increments))
    return (
        inputs.initialization_identical
        and inputs.gyro_identical
        and inputs.force_norm_identical
        and inputs.timestamps_identical
        and inputs.estimator_parameters_identical
        and inputs.a2_formula_consistent
        and sustained_negative
        and values[1] - values[0] >= 0.01
    )
