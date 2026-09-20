"""Contract tests for the D-064 controller observation boundary."""

from __future__ import annotations

from dataclasses import FrozenInstanceError

import numpy as np
import pytest

from core.contracts import (
    ControllerObservation,
    ObservationProviderStatus,
    ObservationSource,
)
from core.state import QuadState, stationary_state


def _observation(
    *,
    state: QuadState | None = None,
    timestamp: float = 1.25,
    validity: bool = True,
    source: ObservationSource = ObservationSource.ESTIMATED,
) -> ControllerObservation:
    return ControllerObservation(
        state=stationary_state() if state is None else state,
        timestamp=timestamp,
        validity=validity,
        source=source,
    )


def test_observation_is_immutable_and_retains_an_immutable_state() -> None:
    observation = _observation()

    with pytest.raises(FrozenInstanceError):
        observation.timestamp = 2.0  # type: ignore[misc]
    with pytest.raises(ValueError):
        observation.state.position_world_m[0] = 1.0


def test_observation_state_is_protected_from_input_array_aliases() -> None:
    position = np.array([1.0, 2.0, 3.0])
    state = QuadState(
        position_world_m=position,
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.zeros(3),
    )
    observation = _observation(state=state)

    position[0] = 99.0

    np.testing.assert_array_equal(observation.state.position_world_m, [1.0, 2.0, 3.0])


def test_observation_accepts_quadstate_structure_without_truth_semantics() -> None:
    state = stationary_state(altitude_m=4.0)

    observation = _observation(state=state, source=ObservationSource.TEST_FAKE)

    assert observation.state is state
    assert observation.source is ObservationSource.TEST_FAKE


@pytest.mark.parametrize("timestamp", [0.0, 1, 1.5])
def test_timestamp_accepts_finite_non_negative_simulation_time(timestamp: float) -> None:
    observation = _observation(timestamp=timestamp)

    assert observation.timestamp == float(timestamp)
    assert isinstance(observation.timestamp, float)


@pytest.mark.parametrize("timestamp", [-1.0, float("nan"), float("inf"), -float("inf")])
def test_timestamp_rejects_negative_or_non_finite_values(timestamp: float) -> None:
    with pytest.raises(ValueError, match="finite and non-negative"):
        _observation(timestamp=timestamp)


@pytest.mark.parametrize("timestamp", [True, "1.0", None])
def test_timestamp_rejects_non_real_values(timestamp: object) -> None:
    with pytest.raises(TypeError, match="simulation-time"):
        ControllerObservation(
            state=stationary_state(),
            timestamp=timestamp,  # type: ignore[arg-type]
            validity=True,
            source=ObservationSource.ESTIMATED,
        )


def test_source_is_required() -> None:
    with pytest.raises(TypeError):
        ControllerObservation(  # type: ignore[call-arg]
            state=stationary_state(),
            timestamp=0.0,
            validity=True,
        )


@pytest.mark.parametrize("source", ["ESTIMATED", "", None])
def test_source_requires_the_explicit_source_enum(source: object) -> None:
    with pytest.raises(TypeError, match="explicit ObservationSource"):
        ControllerObservation(
            state=stationary_state(),
            timestamp=0.0,
            validity=True,
            source=source,  # type: ignore[arg-type]
        )


@pytest.mark.parametrize("source", list(ObservationSource))
def test_every_frozen_source_is_accepted(source: ObservationSource) -> None:
    assert _observation(source=source).source is source


@pytest.mark.parametrize("validity", [True, False])
def test_validity_is_a_whole_observation_boolean(validity: bool) -> None:
    assert _observation(validity=validity).validity is validity


@pytest.mark.parametrize("validity", [0, 1, "true", None])
def test_validity_rejects_non_boolean_values(validity: object) -> None:
    with pytest.raises(TypeError, match="whole observation"):
        ControllerObservation(
            state=stationary_state(),
            timestamp=0.0,
            validity=validity,  # type: ignore[arg-type]
            source=ObservationSource.ESTIMATED,
        )


def test_state_requires_quadstate_compatible_payload() -> None:
    with pytest.raises(TypeError, match="QuadState-compatible"):
        ControllerObservation(
            state=np.zeros(13),  # type: ignore[arg-type]
            timestamp=0.0,
            validity=True,
            source=ObservationSource.ESTIMATED,
        )


def test_provider_status_has_the_frozen_lifecycle_members() -> None:
    assert {status.value for status in ObservationProviderStatus} == {
        "UNINITIALIZED",
        "READY",
        "STALE",
        "INVALID",
        "RESET",
    }


@pytest.mark.parametrize("status", list(ObservationProviderStatus))
def test_reset_is_reachable_from_every_provider_status(
    status: ObservationProviderStatus,
) -> None:
    assert status.can_transition_to(ObservationProviderStatus.RESET)


def test_reset_returns_only_to_reset_or_uninitialized() -> None:
    reset = ObservationProviderStatus.RESET

    assert reset.can_transition_to(ObservationProviderStatus.RESET)
    assert reset.can_transition_to(ObservationProviderStatus.UNINITIALIZED)
    assert not reset.can_transition_to(ObservationProviderStatus.READY)
    assert not reset.can_transition_to(ObservationProviderStatus.STALE)
    assert not reset.can_transition_to(ObservationProviderStatus.INVALID)


@pytest.mark.parametrize(
    ("current", "next_status"),
    [
        (ObservationProviderStatus.UNINITIALIZED, ObservationProviderStatus.READY),
        (ObservationProviderStatus.UNINITIALIZED, ObservationProviderStatus.INVALID),
        (ObservationProviderStatus.READY, ObservationProviderStatus.STALE),
        (ObservationProviderStatus.READY, ObservationProviderStatus.INVALID),
        (ObservationProviderStatus.STALE, ObservationProviderStatus.READY),
        (ObservationProviderStatus.STALE, ObservationProviderStatus.INVALID),
        (ObservationProviderStatus.INVALID, ObservationProviderStatus.INVALID),
    ],
)
def test_lifecycle_allows_only_explicit_operational_transitions(
    current: ObservationProviderStatus,
    next_status: ObservationProviderStatus,
) -> None:
    assert current.can_transition_to(next_status)


@pytest.mark.parametrize(
    ("current", "next_status"),
    [
        (ObservationProviderStatus.UNINITIALIZED, ObservationProviderStatus.STALE),
        (ObservationProviderStatus.READY, ObservationProviderStatus.UNINITIALIZED),
        (ObservationProviderStatus.STALE, ObservationProviderStatus.UNINITIALIZED),
        (ObservationProviderStatus.INVALID, ObservationProviderStatus.READY),
        (ObservationProviderStatus.INVALID, ObservationProviderStatus.STALE),
    ],
)
def test_lifecycle_rejects_transitions_that_bypass_reset_or_initialization(
    current: ObservationProviderStatus,
    next_status: ObservationProviderStatus,
) -> None:
    assert not current.can_transition_to(next_status)


def test_lifecycle_rejects_non_status_transition_targets() -> None:
    with pytest.raises(TypeError, match="ObservationProviderStatus"):
        ObservationProviderStatus.READY.can_transition_to("STALE")  # type: ignore[arg-type]
