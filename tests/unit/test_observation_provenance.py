"""Tests for observation provenance and source isolation."""

from __future__ import annotations

import ast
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
from core.state import stationary_state
from estimation.attitude import MinimalAttitudeEstimator

GRAVITY = 9.80665


def _measurement(time_s: float) -> ImuMeasurement:
    return ImuMeasurement(
        time_s=time_s,
        angular_velocity_body_radps=np.zeros(3),
        specific_force_body_mps2=np.array([0.0, 0.0, GRAVITY]),
    )


def _partial_validity() -> ObservationValidity:
    return ObservationValidity(
        position=FieldValidity.INVALID,
        velocity=FieldValidity.INVALID,
        attitude=FieldValidity.VALID,
        angular_velocity=FieldValidity.VALID,
    )


def test_estimated_source_and_timestamp_survive_adapter() -> None:
    estimator = MinimalAttitudeEstimator(gravity_correction_gain_s=0.0)
    measurement = _measurement(2.0)

    observation = estimator.initialize(measurement)
    adapted = ObservationAdapter.adapt(observation)

    assert observation.source is ObservationSource.ESTIMATED
    assert observation.timestamp == measurement.time_s
    assert observation.field_validity == _partial_validity()
    assert adapted.source is ObservationSource.ESTIMATED
    assert adapted.timestamp == measurement.time_s
    assert adapted.field_validity == _partial_validity()
    assert adapted.controller_state is None


def test_invalid_estimated_observation_does_not_fallback_to_benchmark() -> None:
    observation = ControllerObservation(
        state=stationary_state(),
        timestamp=1.0,
        validity=False,
        source=ObservationSource.ESTIMATED,
    )

    adapted = ObservationAdapter.adapt(observation)

    assert adapted.source is ObservationSource.ESTIMATED
    assert adapted.source.value != ObservationSource.IDEAL_BENCHMARK.value
    assert adapted.validity is False
    assert adapted.controller_state is None


def test_estimation_has_no_simulation_or_controller_imports() -> None:
    roots: set[str] = set()
    for path in Path("estimation").rglob("*.py"):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module is not None:
                roots.add(node.module.split(".", maxsplit=1)[0])

    assert "simulation" not in roots
    assert "controllers" not in roots
    assert "experiments" not in roots
