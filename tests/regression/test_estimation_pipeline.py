"""Standalone regression harness for Measurement -> Estimator -> Observation."""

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
    ObservationValidity,
)
from core.contracts.observation_adapter import ObservationAdapter, ObservationAdapterResult
from core.state import stationary_state
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorContractError

pytestmark = pytest.mark.regression

GRAVITY = 9.80665


def _measurement_sequence(seed: int) -> list[ImuMeasurement]:
    generator = np.random.default_rng(seed)
    return [
        ImuMeasurement(
            time_s=index * 0.01,
            angular_velocity_body_radps=generator.normal(0.0, 0.05, size=3),
            specific_force_body_mps2=np.array([0.0, 0.0, GRAVITY]),
        )
        for index in range(5)
    ]


def _run_estimated_pipeline(
    measurements: list[ImuMeasurement],
) -> tuple[list[ControllerObservation], list[ObservationAdapterResult]]:
    """Run only the approved estimator and observation-adapter boundaries."""
    estimator = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    adapter = ObservationAdapter()

    observations = [estimator.initialize(measurements[0])]
    adapted = [adapter.adapt(observations[0])]
    for measurement in measurements[1:]:
        observation = estimator.update(measurement)
        observations.append(observation)
        adapted.append(adapter.adapt(observation))

    return observations, adapted


def _partial_validity() -> ObservationValidity:
    return ObservationValidity(
        position=FieldValidity.INVALID,
        velocity=FieldValidity.INVALID,
        attitude=FieldValidity.VALID,
        angular_velocity=FieldValidity.VALID,
    )


def test_estimated_pipeline_preserves_source_and_partial_validity() -> None:
    observations, adapted = _run_estimated_pipeline(_measurement_sequence(seed=17))

    for observation, result in zip(observations, adapted, strict=True):
        assert observation.source is ObservationSource.ESTIMATED
        assert observation.validity is False
        assert observation.field_validity == _partial_validity()
        assert result.source is ObservationSource.ESTIMATED
        assert result.field_validity == _partial_validity()
        assert result.controller_state is None
        assert not result.ready


def test_estimated_pipeline_lifecycle_is_explicit() -> None:
    estimator = MinimalAttitudeEstimator()
    measurements = _measurement_sequence(seed=3)

    initial_status = estimator.status
    assert initial_status is ObservationProviderStatus.UNINITIALIZED
    estimator.initialize(measurements[0])
    ready_status = estimator.status
    assert ready_status is ObservationProviderStatus.READY
    estimator.update(measurements[1])

    estimator.reset()

    reset_status = estimator.status
    assert reset_status is ObservationProviderStatus.UNINITIALIZED
    with pytest.raises(EstimatorContractError, match="explicit initialize"):
        estimator.update(measurements[2])


def test_estimated_pipeline_accepts_monotonic_time_and_rejects_time_reversal() -> None:
    estimator = MinimalAttitudeEstimator()
    estimator.initialize(_measurement_sequence(seed=5)[0])
    estimator.update(_measurement_sequence(seed=5)[1])

    with pytest.raises(EstimatorContractError, match="strictly greater"):
        estimator.update(
            ImuMeasurement(
                time_s=0.005,
                angular_velocity_body_radps=np.zeros(3),
                specific_force_body_mps2=np.array([0.0, 0.0, GRAVITY]),
            )
        )


def test_estimated_pipeline_replays_bitwise_for_same_seed_and_measurements() -> None:
    first, first_adapted = _run_estimated_pipeline(_measurement_sequence(seed=29))
    second, second_adapted = _run_estimated_pipeline(_measurement_sequence(seed=29))

    for left, right, left_result, right_result in zip(
        first,
        second,
        first_adapted,
        second_adapted,
        strict=True,
    ):
        np.testing.assert_array_equal(left.state.as_vector(), right.state.as_vector())
        assert left.timestamp == right.timestamp
        assert left.source is right.source
        assert left.validity == right.validity
        assert left.field_validity == right.field_validity
        assert left_result.controller_state is None
        assert right_result.controller_state is None


def test_estimated_and_ideal_benchmark_providers_are_not_interchangeable() -> None:
    estimated, estimated_adapted = _run_estimated_pipeline(_measurement_sequence(seed=41))
    benchmark = ControllerObservation(
        state=stationary_state(altitude_m=2.0),
        timestamp=estimated[0].timestamp,
        validity=True,
        source=ObservationSource.IDEAL_BENCHMARK,
    )
    benchmark_adapted = ObservationAdapter.adapt(benchmark)

    assert estimated[0].source is ObservationSource.ESTIMATED
    assert estimated[0].field_validity == _partial_validity()
    assert estimated_adapted[0].controller_state is None

    assert benchmark.source is ObservationSource.IDEAL_BENCHMARK
    assert benchmark.field_validity == ObservationValidity.all_valid()
    assert benchmark_adapted.controller_state is benchmark.state
    assert benchmark_adapted.ready


def test_adapter_rejects_partial_observation_without_filling_position_or_velocity() -> None:
    estimated, adapted = _run_estimated_pipeline(_measurement_sequence(seed=53))
    before = estimated[0].state.as_vector().copy()

    assert adapted[0].controller_state is None
    np.testing.assert_array_equal(estimated[0].state.as_vector(), before)
    assert estimated[0].field_validity is not None
    assert estimated[0].field_validity.position is FieldValidity.INVALID
    assert estimated[0].field_validity.velocity is FieldValidity.INVALID


def test_harness_has_no_controller_or_simulation_dependency() -> None:
    path = Path(__file__)
    tree = ast.parse(path.read_text(encoding="utf-8"))
    imported_roots: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported_roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            imported_roots.add(node.module.split(".", maxsplit=1)[0])

    assert "controllers" not in imported_roots
    assert "simulation" not in imported_roots
