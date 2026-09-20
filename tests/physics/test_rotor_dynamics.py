"""Physics-level invariants for the isolated rotor-state recurrence."""

from __future__ import annotations

import numpy as np
import pytest

from simulation.motors import (
    FirstOrderRotorModel,
    RotorCommand,
    RotorDynamicsSpec,
    RotorState,
)

pytestmark = pytest.mark.physics


def uniform_command(speed_radps: float, rotor_count: int = 4) -> RotorCommand:
    return RotorCommand(
        rotor_speed_squared_radps2=np.full(rotor_count, speed_radps**2, dtype=float)
    )


def test_step_response_moves_monotonically_and_stays_between_state_and_target(params) -> None:
    model = FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.02))
    command = uniform_command(400.0)
    state = RotorState.at_rest()

    for _ in range(20):
        previous = state.rotor_speed_radps.copy()
        state = model.step(command=command, state=state, params=params, dt_s=0.002).state
        assert np.all(state.rotor_speed_radps >= previous)
        assert np.all(state.rotor_speed_radps <= command.rotor_speed_radps)


def test_explicit_euler_recurrence_matches_its_closed_form(params) -> None:
    tau_m_s = 0.02
    dt_s = 0.002
    steps = 25
    initial = np.array([10.0, 20.0, 30.0, 40.0])
    command = uniform_command(400.0)
    state = RotorState(rotor_speed_radps=initial)
    model = FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=tau_m_s))

    for _ in range(steps):
        state = model.step(command=command, state=state, params=params, dt_s=dt_s).state

    decay = (1.0 - dt_s / tau_m_s) ** steps
    expected = command.rotor_speed_radps + decay * (initial - command.rotor_speed_radps)
    assert state.rotor_speed_radps == pytest.approx(expected, rel=1e-12)


def test_zero_time_constant_matches_the_quasi_static_command_exactly(params) -> None:
    command = uniform_command(400.0)
    result = FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.0)).step(
        command=command,
        state=RotorState(rotor_speed_radps=np.array([1.0, 2.0, 3.0, 4.0])),
        params=params,
        dt_s=0.001,
    )

    assert result.quasi_static
    assert np.array_equal(result.state.rotor_speed_radps, command.rotor_speed_radps)
