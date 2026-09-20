"""Tests for the D-064 observation-to-controller adapter boundary."""

from __future__ import annotations

import ast
from dataclasses import FrozenInstanceError
from pathlib import Path

import numpy as np
import pytest

from core.contracts.observation import ControllerObservation, ObservationSource
from core.contracts.observation_adapter import ObservationAdapter, ObservationAdapterResult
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


def test_valid_observation_exposes_the_existing_pipeline_state_input() -> None:
    state = stationary_state(altitude_m=2.0)
    observation = _observation(state=state)

    result = ObservationAdapter.adapt(observation)

    assert result.controller_state is state
    assert result.ready
    assert result.validity is True


@pytest.mark.parametrize("source", list(ObservationSource))
def test_adapter_preserves_source(source: ObservationSource) -> None:
    observation = _observation(source=source)

    result = ObservationAdapter.adapt(observation)

    assert result.source is source


@pytest.mark.parametrize("timestamp", [0.0, 0.001, 10.5])
def test_adapter_preserves_timestamp(timestamp: float) -> None:
    observation = _observation(timestamp=timestamp)

    result = ObservationAdapter.adapt(observation)

    assert result.timestamp == timestamp


def test_invalid_observation_does_not_silently_expose_controller_state() -> None:
    observation = _observation(
        validity=False,
        source=ObservationSource.ESTIMATED,
        timestamp=3.0,
    )

    result = ObservationAdapter.adapt(observation)

    assert result.controller_state is None
    assert not result.ready
    assert result.validity is False
    assert result.source is observation.source
    assert result.timestamp == observation.timestamp


def test_adapter_does_not_modify_the_input_observation_or_state() -> None:
    state = stationary_state(altitude_m=4.0)
    before = state.as_vector().copy()
    observation = _observation(state=state)

    result = ObservationAdapter.adapt(observation)

    assert result.controller_state is observation.state
    np.testing.assert_array_equal(observation.state.as_vector(), before)
    with pytest.raises(FrozenInstanceError):
        observation.validity = False  # type: ignore[misc]
    with pytest.raises(ValueError):
        observation.state.position_world_m[2] = 9.0


def test_adapter_result_is_immutable() -> None:
    result = ObservationAdapter.adapt(_observation())

    with pytest.raises(FrozenInstanceError):
        result.timestamp = 9.0  # type: ignore[misc]


def test_adapter_rejects_non_observation_input_instead_of_treating_it_as_truth() -> None:
    with pytest.raises(TypeError, match="ControllerObservation"):
        ObservationAdapter.adapt(stationary_state())  # type: ignore[arg-type]


def test_result_rejects_a_valid_flag_without_state() -> None:
    with pytest.raises(ValueError, match=r"valid.*requires"):
        ObservationAdapterResult(
            controller_state=None,
            timestamp=0.0,
            validity=True,
            source=ObservationSource.TEST_FAKE,
        )


def test_result_rejects_invalid_state_passthrough() -> None:
    with pytest.raises(ValueError, match=r"invalid.*cannot expose"):
        ObservationAdapterResult(
            controller_state=stationary_state(),
            timestamp=0.0,
            validity=False,
            source=ObservationSource.TEST_FAKE,
        )


def test_adapter_has_no_simulation_or_controller_dependency() -> None:
    adapter_path = Path("core/contracts/observation_adapter.py")
    tree = ast.parse(adapter_path.read_text(encoding="utf-8"))
    imported_roots: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported_roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            imported_roots.add(node.module.split(".", maxsplit=1)[0])

    assert "simulation" not in imported_roots
    assert "controllers" not in imported_roots
