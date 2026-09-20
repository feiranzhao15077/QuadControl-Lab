"""Tests for D-067 field-level observation validity."""

from __future__ import annotations

import ast
from dataclasses import FrozenInstanceError
from pathlib import Path

import pytest

from core.contracts import (
    ControllerObservation,
    FieldValidity,
    ObservationSource,
    ObservationValidity,
)
from core.contracts.observation_adapter import ObservationAdapter
from core.state import stationary_state


def _partial_validity() -> ObservationValidity:
    return ObservationValidity(
        position=FieldValidity.INVALID,
        velocity=FieldValidity.INVALID,
        attitude=FieldValidity.VALID,
        angular_velocity=FieldValidity.VALID,
    )


def test_full_observation_defaults_to_all_fields_valid() -> None:
    observation = ControllerObservation(
        state=stationary_state(),
        timestamp=1.0,
        validity=True,
        source=ObservationSource.IDEAL_BENCHMARK,
    )

    assert observation.field_validity == ObservationValidity.all_valid()
    assert observation.validity is True
    result = ObservationAdapter.adapt(observation)
    assert result.ready
    assert result.controller_state is observation.state


def test_partial_observation_preserves_field_validity() -> None:
    field_validity = _partial_validity()
    observation = ControllerObservation(
        state=stationary_state(),
        timestamp=2.0,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=field_validity,
    )

    assert observation.field_validity == field_validity
    assert observation.field_validity.attitude is FieldValidity.VALID
    assert observation.field_validity.position is FieldValidity.INVALID
    assert observation.validity is False


def test_partial_validity_is_not_exposed_as_a_controller_state() -> None:
    observation = ControllerObservation(
        state=stationary_state(),
        timestamp=2.0,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=_partial_validity(),
    )

    result = ObservationAdapter.adapt(observation)

    assert result.controller_state is None
    assert not result.ready
    assert result.field_validity == observation.field_validity
    assert result.source is ObservationSource.ESTIMATED


def test_validity_cannot_hide_invalid_fields() -> None:
    with pytest.raises(ValueError, match=r"field_validity\.is_complete"):
        ControllerObservation(
            state=stationary_state(),
            timestamp=0.0,
            validity=True,
            source=ObservationSource.ESTIMATED,
            field_validity=_partial_validity(),
        )


def test_zero_carrier_values_do_not_make_partial_observation_ready() -> None:
    # The QuadState carrier contains zeros for position and velocity, but their
    # invalid markers prevent those values from crossing the controller boundary.
    observation = ControllerObservation(
        state=stationary_state(),
        timestamp=0.0,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=_partial_validity(),
    )

    result = ObservationAdapter.adapt(observation)

    assert result.controller_state is None
    assert not result.ready


def test_ideal_benchmark_remains_full_and_source_traceable() -> None:
    state = stationary_state(altitude_m=3.0)
    observation = ControllerObservation(
        state=state,
        timestamp=4.0,
        validity=True,
        source=ObservationSource.IDEAL_BENCHMARK,
    )

    result = ObservationAdapter.adapt(observation)

    assert result.source is ObservationSource.IDEAL_BENCHMARK
    assert result.validity is True
    assert result.controller_state is state


def test_estimated_partial_observation_never_falls_back_to_benchmark() -> None:
    observation = ControllerObservation(
        state=stationary_state(),
        timestamp=4.0,
        validity=False,
        source=ObservationSource.ESTIMATED,
        field_validity=_partial_validity(),
    )

    result = ObservationAdapter.adapt(observation)

    assert result.source is ObservationSource.ESTIMATED
    assert result.source.value != ObservationSource.IDEAL_BENCHMARK.value
    assert result.controller_state is None


def test_field_validity_is_immutable() -> None:
    validity = _partial_validity()

    with pytest.raises(FrozenInstanceError):
        validity.attitude = FieldValidity.INVALID  # type: ignore[misc]


def test_observation_contract_and_adapter_do_not_import_runtime_layers() -> None:
    for relative_path in (
        "core/contracts/observation.py",
        "core/contracts/observation_adapter.py",
    ):
        tree = ast.parse(Path(relative_path).read_text(encoding="utf-8"))
        imported_roots: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported_roots.update(alias.name.split(".", maxsplit=1)[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module is not None:
                imported_roots.add(node.module.split(".", maxsplit=1)[0])

        assert "simulation" not in imported_roots
        assert "controllers" not in imported_roots
