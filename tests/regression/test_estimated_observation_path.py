"""Regression evidence for the standalone sensor-to-estimated-observation path."""

from __future__ import annotations

import ast
from pathlib import Path

import numpy as np
import pytest

from core.contracts import (
    ControllerObservation,
    FieldValidity,
    ImuMeasurement,
    ObservationProviderStatus,
    ObservationSource,
)
from core.state import QuadState, stationary_state
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorContractError
from estimation.provider_composition import (
    EstimatedObservationProvider,
    ObservationCompositionRoot,
)
from simulation.sensors import IdealImu

pytestmark = pytest.mark.regression

GRAVITY = 9.80665
TIMES = (0.0, 0.01, 0.02, 0.03)


def _truth_sequence() -> list[QuadState]:
    return [
        stationary_state(altitude_m=1.0),
        QuadState(
            position_world_m=np.array([0.0, 0.0, 1.0]),
            velocity_world_mps=np.zeros(3),
            attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
            angular_velocity_body_radps=np.array([0.10, -0.02, 0.03]),
        ),
        QuadState(
            position_world_m=np.array([0.0, 0.0, 1.0]),
            velocity_world_mps=np.zeros(3),
            attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
            angular_velocity_body_radps=np.array([0.08, -0.01, 0.04]),
        ),
        QuadState(
            position_world_m=np.array([0.0, 0.0, 1.0]),
            velocity_world_mps=np.zeros(3),
            attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
            angular_velocity_body_radps=np.array([0.05, 0.00, 0.02]),
        ),
    ]


def _run_observation_path(
    *,
    seed: int,
) -> tuple[list[ImuMeasurement], list[ControllerObservation], str]:
    """Run only truth -> sensor -> estimator -> provider."""
    sensor = IdealImu(
        gyro_noise_std_radps=0.001,
        accel_noise_std_mps2=0.001,
        random_seed=seed,
    )
    estimator = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    root = ObservationCompositionRoot(
        ObservationSource.ESTIMATED,
        estimator=estimator,
    )
    provider = root.create_provider()
    assert isinstance(provider, EstimatedObservationProvider)

    measurements: list[ImuMeasurement] = []
    observations: list[ControllerObservation] = []
    for index, (state, time_s) in enumerate(zip(_truth_sequence(), TIMES, strict=True)):
        measurement = sensor.sample(state=state, time_s=time_s)
        measurements.append(measurement)
        if index == 0:
            observations.append(provider.initialize(measurement))
        else:
            observations.append(provider.update(measurement))

    return measurements, observations, type(provider).__name__


def _import_roots(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    roots: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            roots.add(node.module.split(".", maxsplit=1)[0])
    return roots


def test_sensor_to_estimated_provider_path_preserves_provenance() -> None:
    measurements, observations, provider_type = _run_observation_path(seed=17)

    assert len(measurements) == len(observations) == len(TIMES)
    assert provider_type == "EstimatedObservationProvider"
    for measurement, observation in zip(measurements, observations, strict=True):
        assert observation.source is ObservationSource.ESTIMATED
        assert observation.timestamp == measurement.time_s
        assert observation.validity is False
        assert observation.field_validity is not None
        assert observation.field_validity.position is FieldValidity.INVALID
        assert observation.field_validity.velocity is FieldValidity.INVALID
        assert observation.field_validity.attitude is FieldValidity.VALID
        assert observation.field_validity.angular_velocity is FieldValidity.VALID


def test_observation_path_lifecycle_reset_and_reinitialize() -> None:
    sensor = IdealImu(random_seed=3)
    estimator = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    root = ObservationCompositionRoot(ObservationSource.ESTIMATED, estimator=estimator)
    provider = root.create_provider()
    assert isinstance(provider, EstimatedObservationProvider)

    first = sensor.sample(state=stationary_state(), time_s=0.0)
    second = sensor.sample(state=stationary_state(), time_s=0.01)
    third = sensor.sample(state=stationary_state(), time_s=0.02)

    assert provider.status is ObservationProviderStatus.UNINITIALIZED
    provider.initialize(first)
    provider.update(second)
    assert provider.status.value == ObservationProviderStatus.READY.value

    provider.reset()

    assert provider.status is ObservationProviderStatus.UNINITIALIZED
    with pytest.raises(EstimatorContractError, match="explicit initialize"):
        provider.update(third)

    reinitialized = provider.initialize(third)
    assert reinitialized.source is ObservationSource.ESTIMATED
    assert provider.status.value == ObservationProviderStatus.READY.value


def test_estimated_failure_does_not_activate_ideal_benchmark() -> None:
    sensor = IdealImu(random_seed=5)
    estimator = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    root = ObservationCompositionRoot(ObservationSource.ESTIMATED, estimator=estimator)
    provider = root.create_provider()
    assert isinstance(provider, EstimatedObservationProvider)

    provider.initialize(sensor.sample(state=stationary_state(), time_s=0.0))
    invalid_measurement = ImuMeasurement(
        time_s=0.01,
        angular_velocity_body_radps=np.zeros(3),
        specific_force_body_mps2=np.zeros(3),
    )

    with pytest.raises(EstimatorContractError, match="specific force norm"):
        provider.update(invalid_measurement)

    assert provider.source is ObservationSource.ESTIMATED
    assert provider.status is ObservationProviderStatus.READY


def test_same_seed_and_truth_sequence_replay_observations_bitwise() -> None:
    first_measurements, first_observations, _ = _run_observation_path(seed=29)
    second_measurements, second_observations, _ = _run_observation_path(seed=29)

    for left, right in zip(first_measurements, second_measurements, strict=True):
        np.testing.assert_array_equal(
            left.angular_velocity_body_radps,
            right.angular_velocity_body_radps,
        )
        np.testing.assert_array_equal(
            left.specific_force_body_mps2,
            right.specific_force_body_mps2,
        )
        assert left.time_s == right.time_s

    for left_observation, right_observation in zip(
        first_observations,
        second_observations,
        strict=True,
    ):
        np.testing.assert_array_equal(
            left_observation.state.as_vector(),
            right_observation.state.as_vector(),
        )
        assert left_observation.timestamp == right_observation.timestamp
        assert left_observation.validity == right_observation.validity
        assert left_observation.source is right_observation.source
        assert left_observation.field_validity == right_observation.field_validity


def test_sensor_may_read_truth_but_estimator_and_provider_do_not() -> None:
    truth = QuadState(
        position_world_m=np.array([1.0, -2.0, 3.0]),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.array([0.2, -0.1, 0.05]),
    )
    sensor = IdealImu(random_seed=31)
    measurement = sensor.sample(state=truth, time_s=0.0)

    np.testing.assert_array_equal(
        measurement.angular_velocity_body_radps,
        truth.angular_velocity_body_radps,
    )
    assert not isinstance(measurement, QuadState)

    estimator = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    with pytest.raises(EstimatorContractError, match="ImuMeasurement"):
        estimator.initialize(truth)  # type: ignore[arg-type]

    root = ObservationCompositionRoot(ObservationSource.ESTIMATED, estimator=estimator)
    provider = root.create_provider()
    assert isinstance(provider, EstimatedObservationProvider)
    with pytest.raises(EstimatorContractError, match="ImuMeasurement"):
        provider.initialize(truth, time_s=0.0)  # type: ignore[arg-type]

    repository_root = Path(__file__).resolve().parents[2]
    estimator_roots = _import_roots(repository_root / "estimation" / "attitude" / "estimator.py")
    provider_roots = _import_roots(repository_root / "estimation" / "provider_composition.py")
    forbidden = {"simulation", "controllers", "experiments"}
    assert estimator_roots.isdisjoint(forbidden)
    assert provider_roots.isdisjoint(forbidden)
