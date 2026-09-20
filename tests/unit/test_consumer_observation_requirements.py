"""Tests for the D-068 provider-validity to consumer-requirement contract."""

from __future__ import annotations

import pytest

from core.contracts import (
    ATTITUDE_INNER_LOOP,
    FULL_STATE_OUTER_LOOP,
    ConsumerObservationProfile,
    ConsumerObservationRequirements,
    ControllerObservation,
    FieldValidity,
    ObservationSource,
    ObservationValidity,
    observation_satisfies,
)
from core.contracts.observation_adapter import ObservationAdapter
from core.state import stationary_state


def _attitude_only_observation(
    *, source: ObservationSource = ObservationSource.ESTIMATED
) -> ControllerObservation:
    return ControllerObservation(
        state=stationary_state(),
        timestamp=1.0,
        validity=False,
        source=source,
        field_validity=ObservationValidity(
            position=FieldValidity.INVALID,
            velocity=FieldValidity.INVALID,
            attitude=FieldValidity.VALID,
            angular_velocity=FieldValidity.VALID,
        ),
    )


def _invalid_observation() -> ControllerObservation:
    return ControllerObservation(
        state=stationary_state(),
        timestamp=1.0,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=ObservationValidity.all_invalid(),
    )


def _benchmark_observation() -> ControllerObservation:
    return ControllerObservation(
        state=stationary_state(),
        timestamp=1.0,
        validity=True,
        source=ObservationSource.IDEAL_BENCHMARK,
    )


def test_attitude_inner_loop_profile_requires_only_attitude_and_body_rate() -> None:
    assert ATTITUDE_INNER_LOOP.profile is ConsumerObservationProfile.ATTITUDE_INNER_LOOP
    assert ATTITUDE_INNER_LOOP.position is False
    assert ATTITUDE_INNER_LOOP.velocity is False
    assert ATTITUDE_INNER_LOOP.attitude is True
    assert ATTITUDE_INNER_LOOP.angular_velocity is True


def test_full_state_outer_loop_profile_requires_all_fields() -> None:
    assert FULL_STATE_OUTER_LOOP.profile is ConsumerObservationProfile.FULL_STATE_OUTER_LOOP
    assert FULL_STATE_OUTER_LOOP.position is True
    assert FULL_STATE_OUTER_LOOP.velocity is True
    assert FULL_STATE_OUTER_LOOP.attitude is True
    assert FULL_STATE_OUTER_LOOP.angular_velocity is True


def test_estimated_attitude_only_observation_satisfies_inner_loop() -> None:
    observation = _attitude_only_observation()

    assert observation.validity is False
    assert observation_satisfies(observation, ATTITUDE_INNER_LOOP)


def test_estimated_attitude_only_observation_fails_full_state_outer_loop() -> None:
    observation = _attitude_only_observation()

    assert not observation_satisfies(observation, FULL_STATE_OUTER_LOOP)


@pytest.mark.parametrize("requirements", [ATTITUDE_INNER_LOOP, FULL_STATE_OUTER_LOOP])
def test_ideal_benchmark_satisfies_both_consumer_profiles(
    requirements: ConsumerObservationRequirements,
) -> None:
    assert observation_satisfies(_benchmark_observation(), requirements)


@pytest.mark.parametrize("requirements", [ATTITUDE_INNER_LOOP, FULL_STATE_OUTER_LOOP])
def test_invalid_required_fields_are_rejected(
    requirements: ConsumerObservationRequirements,
) -> None:
    assert not observation_satisfies(_invalid_observation(), requirements)


@pytest.mark.parametrize("source", list(ObservationSource))
def test_source_does_not_change_field_validity_decision(source: ObservationSource) -> None:
    observation = _attitude_only_observation(source=source)

    assert observation_satisfies(observation, ATTITUDE_INNER_LOOP)
    assert not observation_satisfies(observation, FULL_STATE_OUTER_LOOP)
    assert observation.source is source


def test_partial_validity_does_not_trigger_truth_or_zero_fallback() -> None:
    observation = _attitude_only_observation()

    assert observation_satisfies(observation, ATTITUDE_INNER_LOOP)
    result = ObservationAdapter.adapt(observation)

    assert result.controller_state is None
    assert result.source is ObservationSource.ESTIMATED
    assert result.field_validity == observation.field_validity


def test_requirements_are_immutable() -> None:
    with pytest.raises(AttributeError):
        ATTITUDE_INNER_LOOP.attitude = False  # type: ignore[misc]


def test_custom_requirement_rejects_non_boolean_fields() -> None:
    with pytest.raises(TypeError, match="attitude must be a bool"):
        ConsumerObservationRequirements(
            profile=ConsumerObservationProfile.ATTITUDE_INNER_LOOP,
            position=False,
            velocity=False,
            attitude=1,  # type: ignore[arg-type]
            angular_velocity=True,
        )


@pytest.mark.parametrize(
    "observation, requirements",
    [
        (object(), ATTITUDE_INNER_LOOP),
        (_attitude_only_observation(), object()),
    ],
)
def test_satisfaction_requires_explicit_contract_objects(
    observation: object,
    requirements: object,
) -> None:
    with pytest.raises(TypeError):
        observation_satisfies(observation, requirements)  # type: ignore[arg-type]
