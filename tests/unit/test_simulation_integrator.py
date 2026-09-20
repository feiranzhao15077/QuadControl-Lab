"""Phase 6-2-b tests for the formal fixed-step integrator."""

from __future__ import annotations

import math

import numpy as np
import pytest

from simulation.integrator import (
    STATE_DIMENSION,
    IntegratorProtocol,
    RungeKutta4Integrator,
)

pytestmark = pytest.mark.unit


def valid_state() -> np.ndarray:
    state = np.zeros(STATE_DIMENSION, dtype=float)
    state[6] = 1.0
    return state


def test_rk4_satisfies_the_frozen_integrator_protocol() -> None:
    assert isinstance(RungeKutta4Integrator(), IntegratorProtocol)


def test_rk4_advances_a_constant_derivative_exactly() -> None:
    state = valid_state()
    slope = np.zeros(STATE_DIMENSION)
    slope[0:3] = np.array([2.0, -1.0, 0.5])

    result = RungeKutta4Integrator().step(
        derivative=lambda value: slope,
        state=state,
        dt_s=0.25,
    )

    assert result.state[0:3] == pytest.approx(np.array([0.5, -0.25, 0.125]), rel=1e-15)


def test_rk4_evaluates_the_four_classical_stage_states() -> None:
    state = valid_state()
    state[0] = 1.0
    evaluated_at: list[float] = []

    def derivative(value: np.ndarray) -> np.ndarray:
        evaluated_at.append(float(value[0]))
        slope = np.zeros(STATE_DIMENSION)
        slope[0] = value[0]
        return slope

    result = RungeKutta4Integrator().step(derivative=derivative, state=state, dt_s=0.1)

    assert evaluated_at == pytest.approx([1.0, 1.05, 1.0525, 1.10525], rel=1e-15)
    expected = 1.0 + 0.1 + 0.1**2 / 2.0 + 0.1**3 / 6.0 + 0.1**4 / 24.0
    assert result.state[0] == pytest.approx(expected, rel=1e-15)


def test_rk4_is_bit_deterministic_for_identical_inputs() -> None:
    state = valid_state()
    state[0:3] = np.array([0.25, -0.5, 1.0])

    def derivative(value: np.ndarray) -> np.ndarray:
        slope = np.zeros(STATE_DIMENSION)
        slope[0:3] = np.array([value[1], -value[0], value[2] * 0.125])
        return slope

    integrator = RungeKutta4Integrator()
    first = integrator.step(derivative=derivative, state=state, dt_s=0.003)
    second = integrator.step(derivative=derivative, state=state, dt_s=0.003)

    assert np.array_equal(first.state, second.state)
    assert first.quaternion_norm_error_before.hex() == second.quaternion_norm_error_before.hex()
    assert first.quaternion_norm_error_after.hex() == second.quaternion_norm_error_after.hex()


def test_rk4_does_not_modify_the_callers_state_or_expose_a_mutable_result() -> None:
    state = valid_state()
    original = state.copy()

    def derivative(value: np.ndarray) -> np.ndarray:
        value[0] = 99.0
        return np.zeros(STATE_DIMENSION)

    result = RungeKutta4Integrator().step(derivative=derivative, state=state, dt_s=0.01)

    assert np.array_equal(state, original)
    assert result.state[0] == original[0]
    with pytest.raises((TypeError, ValueError)):
        result.state[0] = 1.0


def test_rk4_reports_drift_before_quaternion_legality_is_restored() -> None:
    state = valid_state()

    def derivative(value: np.ndarray) -> np.ndarray:
        del value
        slope = np.zeros(STATE_DIMENSION)
        slope[7] = 1.0
        return slope

    guarded = RungeKutta4Integrator(renormalise_quaternion=True).step(
        derivative=derivative, state=state, dt_s=0.1
    )
    unguarded = RungeKutta4Integrator(renormalise_quaternion=False).step(
        derivative=derivative, state=state, dt_s=0.1
    )

    assert guarded.quaternion_norm_error_before > 0.0
    assert guarded.quaternion_norm_error_after == pytest.approx(0.0, abs=1e-15)
    assert float(np.linalg.norm(guarded.state[6:10])) == pytest.approx(1.0, rel=1e-15)
    assert unguarded.quaternion_norm_error_before == guarded.quaternion_norm_error_before
    assert unguarded.quaternion_norm_error_after == unguarded.quaternion_norm_error_before


@pytest.mark.parametrize("dt_s", [0.0, -0.001, math.nan, math.inf, -math.inf])
def test_rk4_rejects_invalid_time_steps(dt_s: float) -> None:
    with pytest.raises(ValueError, match="dt_s must be positive and finite"):
        RungeKutta4Integrator().step(
            derivative=lambda value: np.zeros_like(value),
            state=valid_state(),
            dt_s=dt_s,
        )


def test_rk4_rejects_malformed_or_non_finite_states() -> None:
    integrator = RungeKutta4Integrator()
    with pytest.raises(ValueError, match="13 components"):
        integrator.step(derivative=lambda value: value, state=np.zeros(3), dt_s=0.01)

    non_finite = valid_state()
    non_finite[2] = math.nan
    with pytest.raises(ValueError, match="state must contain only finite"):
        integrator.step(
            derivative=lambda value: np.zeros_like(value), state=non_finite, dt_s=0.01
        )

    zero_quaternion = valid_state()
    zero_quaternion[6:10] = 0.0
    with pytest.raises(ValueError, match="quaternion must have non-zero norm"):
        integrator.step(
            derivative=lambda value: np.zeros_like(value), state=zero_quaternion, dt_s=0.01
        )


def test_rk4_rejects_malformed_or_non_finite_derivatives() -> None:
    integrator = RungeKutta4Integrator()
    with pytest.raises(ValueError, match="derivative must have 13 components at RK4 k1"):
        integrator.step(
            derivative=lambda value: np.zeros(3), state=valid_state(), dt_s=0.01
        )

    def non_finite_derivative(value: np.ndarray) -> np.ndarray:
        slope = np.zeros_like(value)
        slope[0] = math.inf
        return slope

    with pytest.raises(ValueError, match="derivative must contain only finite values at RK4 k1"):
        integrator.step(
            derivative=non_finite_derivative, state=valid_state(), dt_s=0.01
        )


def test_rk4_rejects_a_zero_norm_advanced_quaternion_when_guarding_legality() -> None:
    state = valid_state()

    def derivative(value: np.ndarray) -> np.ndarray:
        slope = np.zeros_like(value)
        slope[6] = -10.0
        return slope

    with pytest.raises(ValueError, match="advanced quaternion has zero norm"):
        RungeKutta4Integrator(renormalise_quaternion=True).step(
            derivative=derivative, state=state, dt_s=0.1
        )
