"""Unit tests for the explicit minimal attitude-estimator boundary."""

from __future__ import annotations

import ast
from pathlib import Path

import numpy as np
import pytest

from core.contracts import (
    FieldValidity,
    ImuMeasurement,
    ObservationProviderProtocol,
    ObservationProviderStatus,
    ObservationSource,
)
from core.contracts.observation_adapter import ObservationAdapter
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorContractError, EstimatorProtocol

GRAVITY = 9.80665


def _measurement(
    time_s: float,
    *,
    gyro: np.ndarray | None = None,
    specific_force: np.ndarray | None = None,
) -> ImuMeasurement:
    return ImuMeasurement(
        time_s=time_s,
        angular_velocity_body_radps=(
            np.zeros(3) if gyro is None else np.asarray(gyro, dtype=float)
        ),
        specific_force_body_mps2=(
            np.array([0.0, 0.0, GRAVITY])
            if specific_force is None
            else np.asarray(specific_force, dtype=float)
        ),
    )


def test_estimator_implements_the_estimator_and_provider_protocols() -> None:
    estimator = MinimalAttitudeEstimator()

    assert isinstance(estimator, EstimatorProtocol)
    assert isinstance(estimator, ObservationProviderProtocol)


def test_update_cannot_implicitly_initialize() -> None:
    estimator = MinimalAttitudeEstimator()

    with pytest.raises(EstimatorContractError, match="explicit initialize"):
        estimator.update(_measurement(0.0))

    assert estimator.status is ObservationProviderStatus.UNINITIALIZED


def test_initialize_requires_a_gravity_dominated_first_measurement() -> None:
    estimator = MinimalAttitudeEstimator()

    with pytest.raises(EstimatorContractError, match="gravity-dominated"):
        estimator.initialize(
            _measurement(0.0, specific_force=np.array([0.0, 0.0, 1.0]))
        )

    assert estimator.status is ObservationProviderStatus.UNINITIALIZED


def test_initialize_is_explicit_and_returns_partial_estimated_observation() -> None:
    estimator = MinimalAttitudeEstimator()

    observation = estimator.initialize(
        _measurement(2.0, gyro=np.array([0.1, -0.2, 0.3]))
    )

    assert estimator.status is ObservationProviderStatus.READY
    assert observation.source is ObservationSource.ESTIMATED
    assert observation.validity is False
    assert observation.field_validity is not None
    assert observation.field_validity.position is FieldValidity.INVALID
    assert observation.field_validity.velocity is FieldValidity.INVALID
    assert observation.field_validity.attitude is FieldValidity.VALID
    assert observation.field_validity.angular_velocity is FieldValidity.VALID
    assert observation.timestamp == 2.0


def test_first_initialize_sample_does_not_propagate_without_dt() -> None:
    estimator = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)

    observation = estimator.initialize(
        _measurement(0.0, gyro=np.array([1.0, 0.0, 0.0]))
    )

    np.testing.assert_allclose(observation.state.attitude_wb, [1.0, 0.0, 0.0, 0.0])


def test_update_requires_strictly_increasing_measurement_timestamp() -> None:
    estimator = MinimalAttitudeEstimator()
    estimator.initialize(_measurement(1.0))

    with pytest.raises(EstimatorContractError, match="strictly greater"):
        estimator.update(_measurement(1.0))
    with pytest.raises(EstimatorContractError, match="strictly greater"):
        estimator.update(_measurement(0.5))


def test_explicit_time_argument_must_match_measurement_timestamp() -> None:
    estimator = MinimalAttitudeEstimator()
    estimator.initialize(_measurement(0.0), time_s=0.0)

    with pytest.raises(EstimatorContractError, match=r"measurement\.time_s"):
        estimator.update(_measurement(0.1), time_s=0.2)


def test_reset_clears_state_and_returns_to_uninitialized() -> None:
    estimator = MinimalAttitudeEstimator()
    estimator.initialize(_measurement(0.0, gyro=np.array([0.2, 0.0, 0.0])))
    estimator.update(_measurement(0.01, gyro=np.array([0.2, 0.0, 0.0])))

    estimator.reset()

    assert estimator.status is ObservationProviderStatus.UNINITIALIZED
    with pytest.raises(EstimatorContractError, match="explicit initialize"):
        estimator.update(_measurement(0.02))

    replay = estimator.initialize(_measurement(0.0))
    np.testing.assert_allclose(replay.state.attitude_wb, [1.0, 0.0, 0.0, 0.0])


def test_source_and_field_validity_are_preserved_without_fallback() -> None:
    estimator = MinimalAttitudeEstimator()
    observation = estimator.initialize(_measurement(0.0))
    adapted = ObservationAdapter.adapt(observation)

    assert observation.source is ObservationSource.ESTIMATED
    assert adapted.source is ObservationSource.ESTIMATED
    assert adapted.field_validity == observation.field_validity
    assert adapted.controller_state is None
    assert not adapted.ready


def test_replay_with_identical_measurements_is_deterministic() -> None:
    sequence = [
        _measurement(0.0),
        _measurement(0.01, gyro=np.array([0.1, -0.2, 0.05])),
        _measurement(0.02, gyro=np.array([0.1, -0.2, 0.05])),
    ]
    first = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    second = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)

    first_outputs = [first.initialize(sequence[0])]
    first_outputs.extend(first.update(sample) for sample in sequence[1:])
    second_outputs = [second.initialize(sequence[0])]
    second_outputs.extend(second.update(sample) for sample in sequence[1:])

    for left, right in zip(first_outputs, second_outputs, strict=True):
        np.testing.assert_array_equal(left.state.as_vector(), right.state.as_vector())
        assert left.timestamp == right.timestamp
        assert left.source is right.source
        assert left.field_validity == right.field_validity


def test_invalid_measurement_type_is_rejected() -> None:
    estimator = MinimalAttitudeEstimator()

    with pytest.raises(EstimatorContractError, match="ImuMeasurement"):
        estimator.initialize(object())  # type: ignore[arg-type]


def test_estimation_package_has_no_forbidden_runtime_imports() -> None:
    for path in Path("estimation").rglob("*.py"):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        imported_roots: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported_roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module is not None:
                imported_roots.add(node.module.split(".", maxsplit=1)[0])

        assert "simulation" not in imported_roots
        assert "controllers" not in imported_roots
        assert "experiments" not in imported_roots
