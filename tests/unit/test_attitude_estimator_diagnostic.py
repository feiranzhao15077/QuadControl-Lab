"""Snapshot semantics only; no mechanism case or formal experiment is run here."""

from __future__ import annotations

from dataclasses import FrozenInstanceError, replace

import numpy as np
import pytest

from core.contracts import ImuMeasurement
from core.state.quaternion import quaternion_derivative, quaternion_multiply, rotate_world_to_body
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorContractError
from experiments.simulation.environment_fingerprint import EnvironmentFingerprint
from experiments.simulation.estimator_diagnostic_schema import (
    DIAGNOSTIC_SCHEMA_VERSION,
    EstimatorDiagnosticEnvelope,
)

G = 9.80665


def _sample(time_s: float, force: np.ndarray, gyro: np.ndarray | None = None) -> ImuMeasurement:
    return ImuMeasurement(
        time_s=time_s,
        specific_force_body_mps2=force,
        angular_velocity_body_radps=np.zeros(3) if gyro is None else gyro,
    )


def test_off_has_no_snapshot_and_initialize_records_only_executed_values() -> None:
    off = MinimalAttitudeEstimator()
    off.initialize(_sample(0.0, np.array([0.0, 0.0, G])))
    assert off.diagnostic_snapshot is None

    on = MinimalAttitudeEstimator(diagnostics_enabled=True)
    observation = on.initialize(_sample(0.0, np.array([0.0, 0.0, G])))
    record = on.diagnostic_snapshot
    assert record is not None
    assert record.event_kind == "INITIALIZE"
    assert record.sample_index is None
    assert record.correction_gate_pass is None
    assert record.gate_reason == "INITIALIZATION_NORM_ACCEPTED"
    for name in (
        "dt_s", "q_pred_wb", "predicted_up_body",
        "measured_specific_force_direction_body", "alignment_error_body",
        "correction_fraction", "delta_q_body",
    ):
        assert getattr(record, name) is None
    np.testing.assert_array_equal(record.q_after_correction_wb, observation.attitude)


def test_pass_snapshot_contains_the_increment_applied_to_prediction() -> None:
    estimator = MinimalAttitudeEstimator(diagnostics_enabled=True)
    estimator.initialize(_sample(0.0, np.array([0.0, 0.0, G])))
    gyro = np.array([0.2, 0.0, 0.0])
    observation = estimator.update(_sample(0.01, np.array([0.0, 0.0, G]), gyro))
    record = estimator.diagnostic_snapshot
    assert record is not None
    assert record.event_kind == "UPDATE"
    assert record.correction_gate_pass is True
    assert record.gate_reason == "APPLIED"
    assert record.dt_s == 0.01
    assert record.specific_force_norm == G
    np.testing.assert_array_equal(record.corrected_gyro_body_radps, gyro)
    assert record.q_pred_wb is not None
    assert record.predicted_up_body is not None
    assert record.measured_specific_force_direction_body is not None
    assert record.alignment_error_body is not None
    assert record.delta_q_body is not None
    predicted = np.array([1.0, 0.0, 0.0, 0.0]) + 0.01 * quaternion_derivative(
        np.array([1.0, 0.0, 0.0, 0.0]), gyro
    )
    predicted /= np.linalg.norm(predicted)
    np.testing.assert_array_equal(record.q_pred_wb, predicted)
    np.testing.assert_array_equal(
        record.predicted_up_body, rotate_world_to_body(predicted, np.array([0.0, 0.0, 1.0]))
    )
    np.testing.assert_array_equal(record.measured_specific_force_direction_body, [0.0, 0.0, 1.0])
    np.testing.assert_array_equal(
        record.alignment_error_body,
        np.cross(record.measured_specific_force_direction_body, record.predicted_up_body),
    )
    assert record.correction_fraction == 0.03
    expected = quaternion_multiply(record.q_pred_wb, record.delta_q_body)
    expected /= np.linalg.norm(expected)
    np.testing.assert_array_equal(record.q_after_correction_wb, expected)
    np.testing.assert_array_equal(record.q_after_correction_wb, observation.attitude)
    for name in (
        "specific_force_body_mps2", "angular_velocity_body_radps", "corrected_gyro_body_radps",
        "q_pred_wb", "predicted_up_body", "measured_specific_force_direction_body",
        "alignment_error_body", "delta_q_body", "q_after_correction_wb",
    ):
        value = getattr(record, name)
        assert value is not None
        with pytest.raises(ValueError):
            value.setflags(write=True)


def test_skip_has_identity_increment_and_invalid_measurement_keeps_exception() -> None:
    estimator = MinimalAttitudeEstimator(diagnostics_enabled=True)
    estimator.initialize(_sample(0.0, np.array([0.0, 0.0, G])))
    estimator.update(_sample(0.01, np.array([0.0, 0.0, G + 1.0])))
    record = estimator.diagnostic_snapshot
    assert record is not None
    assert record.correction_gate_pass is False
    assert record.gate_reason == "SKIPPED_NORM_GATE"
    assert record.predicted_up_body is None
    assert record.measured_specific_force_direction_body is None
    assert record.alignment_error_body is None
    assert record.correction_fraction is None
    np.testing.assert_array_equal(record.delta_q_body, [1.0, 0.0, 0.0, 0.0])
    np.testing.assert_array_equal(record.q_after_correction_wb, record.q_pred_wb)
    with pytest.raises(EstimatorContractError, match="strictly greater"):
        estimator.update(_sample(0.01, np.array([0.0, 0.0, G])))
    assert estimator.diagnostic_snapshot is record
    estimator.reset()
    assert estimator.diagnostic_snapshot is None


def test_snapshot_owns_bytes_and_cannot_mutate_estimator_or_observation() -> None:
    force = np.array([0.0, 0.0, G])
    estimator = MinimalAttitudeEstimator(diagnostics_enabled=True)
    observation = estimator.initialize(_sample(0.0, force))
    record = estimator.diagnostic_snapshot
    assert record is not None
    force[2] = -100.0
    assert record.specific_force_body_mps2[2] == G
    with pytest.raises(ValueError):
        record.specific_force_body_mps2.setflags(write=True)
    with pytest.raises(ValueError):
        record.q_after_correction_wb.setflags(write=True)
    with pytest.raises(FrozenInstanceError):
        record.event_kind = "UPDATE"  # type: ignore[misc]
    np.testing.assert_array_equal(observation.attitude, record.q_after_correction_wb)
    latest = estimator.diagnostic_snapshot
    assert latest is not None
    np.testing.assert_array_equal(observation.attitude, latest.q_after_correction_wb)


def test_independent_schema_requires_code_identity_and_valid_parent_pair() -> None:
    envelope = EstimatorDiagnosticEnvelope(
        instrumentation_code_revision="a" * 40,
        instrumentation_source_sha256="b" * 64,
        configuration_hash="c" * 64,
        environment_fingerprint=EnvironmentFingerprint(
            python_version="3.11.9",
            platform="test-platform",
            dependencies=(("numpy", "2.4.6"), ("PyYAML", "6.0.3"), ("scipy", "1.17.1")),
        ),
    )
    assert envelope.schema_version == DIAGNOSTIC_SCHEMA_VERSION
    assert envelope.parent_experiment_id is None
    with pytest.raises(ValueError, match="three complete"):
        replace(envelope, parent_experiment_id="parent")
    with pytest.raises(ValueError, match="instrumentation_code_revision"):
        replace(envelope, instrumentation_code_revision="")
    with pytest.raises(ValueError, match="cannot be the frozen"):
        replace(
            envelope,
            instrumentation_code_revision="cf13a880b1a94fefc6483f9084baf0cda9e85301",
        )
    parent = replace(
        envelope,
        parent_experiment_id="phase3-paired-attitude_step-f10822c4aecb",
        parent_artifact_hashes=(
            ("manifest.json", "d" * 64),
            ("IDEAL_BENCHMARK.json", "e" * 64),
            ("ESTIMATED_ATTITUDE_LOOP.json", "f" * 64),
        ),
    )
    assert len(parent.parent_artifact_hashes) == 3
    with pytest.raises(ValueError, match="three complete"):
        replace(parent, parent_artifact_hashes=parent.parent_artifact_hashes[:2])
