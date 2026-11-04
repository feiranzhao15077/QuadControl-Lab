"""Unit tests for the 13-dimensional state representation.

MATHEMATICAL BASIS (math first, then test, then code - D-006)
------------------------------------------------------------
* S-1  state vector x = [p, v, q_wb, omega_b]^T in R^13, frozen order
* S-2  unit-norm constraint on the quaternion
* S-3  the state lives on R^3 x R^3 x S^3 x R^3 (dim 12) embedded in R^13
* S-4  derived: Euler ZYX from the quaternion
* S-5  derived: v_b = R_wb^T v
* S-6  derived: omega_w = R_wb omega_b
* S-7' derived: altitude h = p_z (ENU up axis)
* SD-6 ruling (D-024): allocation-outcome information is NOT part of the state

Derived quantities must never be stored twice, so these tests check that each one
is recomputed from the same attitude rather than cached independently.
"""

from __future__ import annotations

import dataclasses
from dataclasses import FrozenInstanceError

import numpy as np
import pytest

from core.state import (
    STATE_DIMENSION,
    QuadState,
    StateError,
    euler_zyx_from_quaternion,
    quaternion_from_euler_zyx,
    rotation_from_quaternion,
)

pytestmark = pytest.mark.unit

RNG = np.random.default_rng(7)
TIGHT = 1e-12


def make_state() -> QuadState:
    return QuadState(
        position_world_m=np.array([1.0, 2.0, 3.0]),
        velocity_world_mps=np.array([0.5, -0.5, 0.25]),
        attitude_wb=quaternion_from_euler_zyx(0.1, -0.2, 0.3),
        angular_velocity_body_radps=np.array([0.01, 0.02, 0.03]),
    )


# ---------------------------------------------------------------------------
# Construction, shape and finiteness validation
# ---------------------------------------------------------------------------
def test_quadstate__valid_input__stores_the_four_groups() -> None:
    state = make_state()
    assert state.position_world_m.shape == (3,)
    assert state.velocity_world_mps.shape == (3,)
    assert state.attitude_wb.shape == (4,)
    assert state.angular_velocity_body_radps.shape == (3,)


@pytest.mark.parametrize(
    ("field", "bad"),
    [
        ("position_world_m", np.zeros(2)),
        ("velocity_world_mps", np.zeros(4)),
        ("attitude_wb", np.zeros(3)),
        ("angular_velocity_body_radps", np.zeros(2)),
    ],
)
def test_quadstate__wrong_shape__raises_state_error(field: str, bad: np.ndarray) -> None:
    kwargs = {
        "position_world_m": np.zeros(3),
        "velocity_world_mps": np.zeros(3),
        "attitude_wb": np.array([1.0, 0.0, 0.0, 0.0]),
        "angular_velocity_body_radps": np.zeros(3),
    }
    kwargs[field] = bad
    with pytest.raises(StateError):
        QuadState(**kwargs)


def test_quadstate__non_finite_entry__raises_state_error() -> None:
    with pytest.raises(StateError):
        QuadState(
            position_world_m=np.array([1.0, np.nan, 3.0]),
            velocity_world_mps=np.zeros(3),
            attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
            angular_velocity_body_radps=np.zeros(3),
        )


def test_quadstate__zero_quaternion__raises_state_error() -> None:
    # A zero quaternion has no attitude and cannot be normalised.
    with pytest.raises(StateError):
        QuadState(
            position_world_m=np.zeros(3),
            velocity_world_mps=np.zeros(3),
            attitude_wb=np.zeros(4),
            angular_velocity_body_radps=np.zeros(3),
        )


def test_quadstate__slightly_non_unit_quaternion__is_accepted_for_monitoring() -> None:
    # Integration always leaves a small radial drift; rejecting it at construction
    # would make the renormalisation policy (S-2/S-3) impossible to implement. The
    # drift must be *observable*, not fatal. For q = [1, e, 0, 0] the drift is about
    # e^2/2, so e = 1e-4 yields the ~5e-9 magnitude that RK4 actually produces.
    drifted = np.array([1.0, 1e-4, 0.0, 0.0])
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=drifted,
        angular_velocity_body_radps=np.zeros(3),
    )
    assert state.quaternion_norm_error == pytest.approx(5.0e-9, rel=1e-2)


def test_quadstate__drifted_attitude__still_reports_derived_quantities() -> None:
    # The integrator must be able to evaluate the dynamics *before* it
    # renormalises, so drift must never block rotation_wb / euler_zyx_rad / repr.
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 1e-4, 0.0, 0.0]),
        angular_velocity_body_radps=np.zeros(3),
    )
    assert state.rotation_wb.shape == (3, 3)
    assert np.linalg.norm(state.rotation_wb.T @ state.rotation_wb - np.eye(3)) < 1e-12
    assert repr(state)


# ---------------------------------------------------------------------------
# Immutability (arrays must not be writable through the state)
# ---------------------------------------------------------------------------
def test_quadstate__stored_arrays__are_read_only() -> None:
    state = make_state()
    with pytest.raises(ValueError):
        state.position_world_m[0] = 99.0


def test_quadstate__attribute_assignment__is_rejected() -> None:
    state = make_state()
    with pytest.raises(FrozenInstanceError):
        state.position_world_m = np.zeros(3)  # type: ignore[misc]


def test_quadstate__mutating_the_input_array__does_not_change_the_state() -> None:
    position = np.array([1.0, 2.0, 3.0])
    state = QuadState(
        position_world_m=position,
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.zeros(3),
    )
    position[0] = 42.0
    assert state.position_world_m[0] == 1.0


# ---------------------------------------------------------------------------
# S-1: the frozen 13-dimensional vector form
# ---------------------------------------------------------------------------
def test_state_dimension__is_thirteen() -> None:
    assert STATE_DIMENSION == 13


def test_as_vector__state__has_the_frozen_component_order() -> None:
    state = make_state()
    vector = state.as_vector()
    assert vector.shape == (13,)
    assert np.allclose(vector[0:3], state.position_world_m)
    assert np.allclose(vector[3:6], state.velocity_world_mps)
    assert np.allclose(vector[6:10], state.attitude_wb)
    assert np.allclose(vector[10:13], state.angular_velocity_body_radps)


def test_from_vector__round_trip__recovers_the_same_state() -> None:
    state = make_state()
    restored = QuadState.from_vector(state.as_vector())
    assert np.allclose(restored.as_vector(), state.as_vector(), atol=TIGHT)


def test_compact_state_keeps_bytes_and_validates_the_snapshot() -> None:
    vector = np.array([-0., 0., 2., 0., 0., 0., 1.0001, 0., 0., 0., .01, 0., -0.])
    expected = QuadState.from_vector(vector)
    actual = QuadState.from_vector_compact(vector)
    assert actual.as_vector().tobytes() == expected.as_vector().tobytes()
    vector[0] = 1.
    assert actual.as_vector().tobytes() == expected.as_vector().tobytes()
    with pytest.raises(ValueError):
        actual.position_world_m.setflags(write=True)
    vector[6] = 0.
    with pytest.raises(StateError, match="zero norm"):
        QuadState.from_vector_compact(vector)
    vector[12] = np.nan
    with pytest.raises(StateError, match="angular_velocity"):
        QuadState.from_vector_compact(vector)


@pytest.mark.parametrize("length", [12, 14, 0])
def test_from_vector__wrong_length__raises_state_error(length: int) -> None:
    with pytest.raises(StateError):
        QuadState.from_vector(np.zeros(length))


# ---------------------------------------------------------------------------
# S-2 / S-3: normalisation and drift monitoring
# ---------------------------------------------------------------------------
def test_normalised__drifting_quaternion__restores_unit_norm() -> None:
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.02, 0.0, 0.0]),
        angular_velocity_body_radps=np.zeros(3),
    )
    assert state.quaternion_norm_error == pytest.approx(2.0e-4, rel=1e-2)
    assert state.normalised().quaternion_norm_error < TIGHT


def test_normalised__preserves_the_attitude_direction() -> None:
    q = np.array([1.0, 0.3, -0.2, 0.1])
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=q,
        angular_velocity_body_radps=np.zeros(3),
    )
    normalised = state.normalised()
    assert np.allclose(
        rotation_from_quaternion(normalised.attitude_wb),
        rotation_from_quaternion(q / np.linalg.norm(q)),
        atol=TIGHT,
    )


def test_normalised__leaves_the_other_groups_untouched() -> None:
    state = make_state()
    normalised = state.normalised()
    assert np.array_equal(normalised.position_world_m, state.position_world_m)
    assert np.array_equal(normalised.velocity_world_mps, state.velocity_world_mps)
    assert np.array_equal(normalised.angular_velocity_body_radps, state.angular_velocity_body_radps)


# ---------------------------------------------------------------------------
# S-4 / S-5 / S-6 / S-7': derived quantities
# ---------------------------------------------------------------------------
def test_rotation_wb__state__equals_the_matrix_from_the_stored_quaternion() -> None:
    state = make_state()
    assert np.allclose(state.rotation_wb, rotation_from_quaternion(state.attitude_wb), atol=TIGHT)


def test_altitude_m__is_the_enu_up_component_of_position() -> None:
    assert make_state().altitude_m == pytest.approx(3.0)


def test_euler_zyx_rad__matches_the_quaternion_extraction() -> None:
    state = make_state()
    assert np.allclose(
        state.euler_zyx_rad, euler_zyx_from_quaternion(state.attitude_wb), atol=TIGHT
    )


def test_velocity_body_mps__is_the_world_velocity_rotated_into_the_body_frame() -> None:
    state = make_state()
    assert np.allclose(
        state.velocity_body_mps, state.rotation_wb.T @ state.velocity_world_mps, atol=TIGHT
    )


def test_angular_velocity_world_radps__is_the_body_rate_rotated_into_the_world() -> None:
    for _ in range(50):
        state = QuadState(
            position_world_m=np.zeros(3),
            velocity_world_mps=np.zeros(3),
            attitude_wb=quaternion_from_euler_zyx(*RNG.uniform(-1.2, 1.2, size=3)),
            angular_velocity_body_radps=RNG.normal(size=3),
        )
        assert np.allclose(
            state.angular_velocity_world_radps,
            state.rotation_wb @ state.angular_velocity_body_radps,
            atol=TIGHT,
        )


def test_derived_quantities__sub_index_cancellation__is_consistent() -> None:
    # omega_w = R_wb omega_b and v_b = R_wb^T v must use the same attitude, so
    # rotating the body velocity back into the world must return the input.
    state = make_state()
    assert np.allclose(
        state.rotation_wb @ state.velocity_body_mps, state.velocity_world_mps, atol=TIGHT
    )


# ---------------------------------------------------------------------------
# SD-6 ruling (D-024): allocation outcomes are NOT state
# ---------------------------------------------------------------------------
def test_state__carries_no_allocation_outcome_fields() -> None:
    # The N-8/N-11 rulings put feasibility information in the mixer's output
    # contract, not in the 13-dimensional state. Adding such a field here would
    # silently change the frozen state definition.
    forbidden = {"allocation_ok", "saturation", "alpha", "failure_reason", "violation_index"}
    field_names = {field.name for field in dataclasses.fields(make_state())}
    assert not (forbidden & field_names)
