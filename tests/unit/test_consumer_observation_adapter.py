"""Tests for the consumer-scoped D-068 observation adapter."""

from __future__ import annotations

import ast
from dataclasses import FrozenInstanceError
from pathlib import Path

import numpy as np
import pytest

from core.contracts import (
    ConsumerObservationAdapter,
    ConsumerObservationProfile,
    ControllerObservation,
    FieldValidity,
    ObservationSource,
    ObservationValidity,
)
from core.contracts.observation_adapter import ObservationAdapter
from core.state import stationary_state


def _estimated_attitude_only() -> ControllerObservation:
    return ControllerObservation(
        state=stationary_state(altitude_m=2.0),
        timestamp=3.5,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=ObservationValidity(
            position=FieldValidity.INVALID,
            velocity=FieldValidity.INVALID,
            attitude=FieldValidity.VALID,
            angular_velocity=FieldValidity.VALID,
        ),
    )


def _ideal_benchmark() -> ControllerObservation:
    return ControllerObservation(
        state=stationary_state(altitude_m=4.0),
        timestamp=5.0,
        validity=True,
        source=ObservationSource.IDEAL_BENCHMARK,
    )


def test_estimated_attitude_only_is_accepted_by_inner_loop() -> None:
    observation = _estimated_attitude_only()

    result = ConsumerObservationAdapter.adapt(
        observation,
        ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
    )

    assert result.accepted is True
    assert result.state_view is not None
    assert result.state_view.state is observation.state
    assert result.profile is ConsumerObservationProfile.ATTITUDE_INNER_LOOP


def test_same_estimated_observation_is_rejected_by_full_state_outer_loop() -> None:
    result = ConsumerObservationAdapter.adapt(
        _estimated_attitude_only(),
        ConsumerObservationProfile.FULL_STATE_OUTER_LOOP,
    )

    assert result.accepted is False
    assert result.state_view is None
    assert result.rejection_reason is not None


@pytest.mark.parametrize(
    "profile",
    [
        ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
        ConsumerObservationProfile.FULL_STATE_OUTER_LOOP,
    ],
)
def test_ideal_benchmark_is_accepted_by_both_profiles(
    profile: ConsumerObservationProfile,
) -> None:
    result = ConsumerObservationAdapter.adapt(_ideal_benchmark(), profile)

    assert result.accepted is True
    assert result.state_view is not None
    assert result.validity is True
    assert result.field_validity.is_complete


def test_partial_observation_never_becomes_aggregate_valid() -> None:
    observation = _estimated_attitude_only()
    result = ConsumerObservationAdapter.adapt(
        observation,
        ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
    )

    assert observation.validity is False
    assert result.validity is False
    assert result.state_view is not None
    assert result.state_view.validity is False


def test_source_and_timestamp_are_preserved_without_fallback() -> None:
    observation = _estimated_attitude_only()

    accepted = ConsumerObservationAdapter.adapt(
        observation,
        ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
    )
    rejected = ConsumerObservationAdapter.adapt(
        observation,
        ConsumerObservationProfile.FULL_STATE_OUTER_LOOP,
    )

    assert accepted.source is ObservationSource.ESTIMATED
    assert accepted.timestamp == observation.timestamp
    assert accepted.state_view is not None
    assert accepted.state_view.source is ObservationSource.ESTIMATED
    assert rejected.source is ObservationSource.ESTIMATED
    assert rejected.timestamp == observation.timestamp
    assert rejected.source.value != ObservationSource.IDEAL_BENCHMARK.value


def test_adapter_does_not_modify_the_original_observation() -> None:
    observation = _estimated_attitude_only()
    before = observation.state.as_vector().copy()
    before_validity = observation.field_validity

    result = ConsumerObservationAdapter.adapt(
        observation,
        ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
    )

    assert result.state_view is not None
    np.testing.assert_array_equal(observation.state.as_vector(), before)
    assert observation.field_validity == before_validity
    with pytest.raises(FrozenInstanceError):
        observation.validity = True  # type: ignore[misc]


def test_same_input_produces_the_same_consumer_view() -> None:
    observation = _estimated_attitude_only()

    left = ConsumerObservationAdapter.adapt(
        observation,
        ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
    )
    right = ConsumerObservationAdapter.adapt(
        observation,
        ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
    )

    assert left.accepted == right.accepted
    assert left.profile is right.profile
    assert left.timestamp == right.timestamp
    assert left.validity == right.validity
    assert left.source is right.source
    assert left.field_validity == right.field_validity
    assert left.state_view is not None
    assert right.state_view is not None
    np.testing.assert_array_equal(
        left.state_view.state.as_vector(),
        right.state_view.state.as_vector(),
    )


def test_adapter_has_no_simulation_or_controller_imports() -> None:
    adapter_path = Path("core/contracts/consumer_observation_adapter.py")
    tree = ast.parse(adapter_path.read_text(encoding="utf-8"))
    imported_roots: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported_roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            imported_roots.add(node.module.split(".", maxsplit=1)[0])

    assert "simulation" not in imported_roots
    assert "controllers" not in imported_roots


def test_existing_complete_only_adapter_still_rejects_partial_observation() -> None:
    result = ObservationAdapter.adapt(_estimated_attitude_only())

    assert result.controller_state is None
    assert result.validity is False
    assert result.source is ObservationSource.ESTIMATED
