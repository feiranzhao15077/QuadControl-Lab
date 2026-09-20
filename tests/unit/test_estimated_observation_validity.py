"""Audit tests for the estimated-observation boundary and provenance."""

from __future__ import annotations

import ast
import inspect
from pathlib import Path

import numpy as np

from core.contracts import (
    ControllerObservation,
    FieldValidity,
    ImuMeasurement,
    ObservationSource,
    ObservationValidity,
)
from core.contracts.observation_adapter import ObservationAdapter
from core.state import QuadState, stationary_state
from estimation.attitude import MinimalAttitudeEstimator

GRAVITY = 9.80665


def _estimated_observation() -> ControllerObservation:
    estimator = MinimalAttitudeEstimator()
    return estimator.initialize(
        ImuMeasurement(
            time_s=0.0,
            angular_velocity_body_radps=np.zeros(3),
            specific_force_body_mps2=np.array([0.0, 0.0, GRAVITY]),
        )
    )


def _partial_carrier() -> QuadState:
    return QuadState(
        position_world_m=np.array([11.0, 12.0, 13.0]),
        velocity_world_mps=np.array([21.0, 22.0, 23.0]),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.zeros(3),
    )


def _partial_validity() -> ObservationValidity:
    return ObservationValidity(
        position=FieldValidity.INVALID,
        velocity=FieldValidity.INVALID,
        attitude=FieldValidity.VALID,
        angular_velocity=FieldValidity.VALID,
    )


def test_estimated_observation_has_only_attitude_and_rate_valid() -> None:
    observation = _estimated_observation()

    assert observation.source is ObservationSource.ESTIMATED
    assert observation.validity is False
    assert observation.field_validity == _partial_validity()
    assert observation.field_validity is not None
    assert observation.field_validity.attitude is FieldValidity.VALID
    assert observation.field_validity.angular_velocity is FieldValidity.VALID
    assert observation.field_validity.position is FieldValidity.INVALID
    assert observation.field_validity.velocity is FieldValidity.INVALID


def test_partial_quadstate_carrier_is_not_a_full_estimated_state() -> None:
    observation = ControllerObservation(
        state=_partial_carrier(),
        timestamp=1.0,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=_partial_validity(),
    )

    adapted = ObservationAdapter.adapt(observation)

    assert observation.state.position_world_m[0] == 11.0
    assert observation.state.velocity_world_mps[0] == 21.0
    assert adapted.controller_state is None
    assert not adapted.ready


def test_ideal_benchmark_remains_full_and_adaptable() -> None:
    observation = ControllerObservation(
        state=stationary_state(altitude_m=2.0),
        timestamp=1.0,
        validity=True,
        source=ObservationSource.IDEAL_BENCHMARK,
    )

    adapted = ObservationAdapter.adapt(observation)

    assert observation.source is ObservationSource.IDEAL_BENCHMARK
    assert observation.field_validity == ObservationValidity.all_valid()
    assert observation.validity is True
    assert adapted.controller_state is observation.state
    assert adapted.ready


def test_estimated_source_does_not_fallback_to_ideal_benchmark() -> None:
    observation = _estimated_observation()
    adapted = ObservationAdapter.adapt(observation)

    assert observation.source is ObservationSource.ESTIMATED
    assert adapted.source is ObservationSource.ESTIMATED
    assert adapted.source.value != ObservationSource.IDEAL_BENCHMARK.value
    assert adapted.controller_state is None


def test_estimator_public_methods_do_not_accept_truth_state() -> None:
    for method_name in ("initialize", "update"):
        parameters = inspect.signature(
            getattr(MinimalAttitudeEstimator, method_name)
        ).parameters
        assert set(parameters) == {"self", "measurement", "time_s"}
        assert "state" not in parameters
        assert "truth" not in parameters


def test_estimation_modules_have_no_forbidden_imports() -> None:
    forbidden_roots = {"simulation", "experiments", "controllers"}

    for path in Path("estimation").rglob("*.py"):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        imported_roots: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported_roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module is not None:
                imported_roots.add(node.module.split(".", maxsplit=1)[0])

        assert imported_roots.isdisjoint(forbidden_roots)


def test_adapter_does_not_construct_or_supplement_invalid_fields() -> None:
    observation = ControllerObservation(
        state=_partial_carrier(),
        timestamp=2.0,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=_partial_validity(),
    )
    before = observation.state.as_vector().copy()

    result = ObservationAdapter.adapt(observation)

    np.testing.assert_array_equal(observation.state.as_vector(), before)
    assert result.controller_state is None
    assert result.field_validity == observation.field_validity
