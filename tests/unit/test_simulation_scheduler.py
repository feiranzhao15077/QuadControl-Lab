"""State, held-input and discrete-time contracts of the formal scheduler."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pytest

from simulation.clock import SimulationClock, SimulationStep
from simulation.integrator import RungeKutta4Integrator
from simulation.scheduler import SchedulerHooks, SimulationScheduler

pytestmark = pytest.mark.unit

STATE_DIMENSION = 13


def _initial_state(*, first_component: float = 0.0) -> np.ndarray:
    state = np.zeros(STATE_DIMENSION)
    state[0] = first_component
    state[6] = 1.0
    return state


def _clock(
    *,
    dt_physics_s: float = 0.2,
    dt_control_s: float = 0.2,
    dt_sensor_s: float = 0.2,
    duration_s: float = 0.2,
) -> SimulationClock:
    return SimulationClock(
        dt_physics_s=dt_physics_s,
        dt_control_s=dt_control_s,
        dt_sensor_s=dt_sensor_s,
        duration_s=duration_s,
    )


def test_rk4_receives_the_exact_state_dependent_stage_states() -> None:
    """Prove state coupling, not merely that the callback was invoked four times."""
    stage_states: list[np.ndarray] = []

    def dynamics(
        step: SimulationStep, state_under_test: np.ndarray, command: object | None
    ) -> np.ndarray:
        del step, command
        stage_states.append(state_under_test.copy())
        derivative = np.zeros(STATE_DIMENSION)
        derivative[0] = state_under_test[0] + 1.0
        return derivative

    scheduler = SimulationScheduler(clock=_clock(), integrator=RungeKutta4Integrator())
    scheduler.run(
        initial_state=_initial_state(),
        hooks=SchedulerHooks(on_dynamics=dynamics),
    )

    # For x' = x + 1, x0 = 0 and dt = 0.2, classical RK4 evaluates at:
    # x0, x0 + dt*k1/2, x0 + dt*k2/2, x0 + dt*k3.
    np.testing.assert_allclose(
        [state[0] for state in stage_states],
        [0.0, 0.1, 0.11, 0.222],
        rtol=0.0,
        atol=1e-15,
    )
    assert len({state[0] for state in stage_states}) == 4


@dataclass(frozen=True, slots=True)
class _Command:
    sequence: int


@dataclass(frozen=True, slots=True)
class _PlantInput:
    physics_step: int


def test_held_command_is_identical_across_stages_and_until_next_control_boundary() -> None:
    commands_seen: list[object | None] = []
    produced: list[_Command] = []

    def control(step: SimulationStep, payload: object | None) -> _Command:
        del payload
        command = _Command(sequence=step.step_index)
        produced.append(command)
        return command

    def dynamics(
        step: SimulationStep, state_under_test: np.ndarray, command: object | None
    ) -> np.ndarray:
        del step, state_under_test
        commands_seen.append(command)
        return np.zeros(STATE_DIMENSION)

    clock = _clock(
        dt_physics_s=0.1,
        dt_control_s=0.2,
        dt_sensor_s=0.1,
        duration_s=0.3,
    )
    SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator()).run(
        initial_state=_initial_state(),
        hooks=SchedulerHooks(on_control=control, on_dynamics=dynamics),
    )

    assert produced == [_Command(sequence=0), _Command(sequence=2)]
    assert all(command is produced[0] for command in commands_seen[:8])
    assert all(command is produced[1] for command in commands_seen[8:12])


def test_plant_input_updates_once_per_physics_step_and_is_held_across_rk4_stages() -> None:
    commands: list[_Command] = []
    command_at_plant_update: list[_Command] = []
    plant_inputs_seen: list[object | None] = []
    produced_plant_inputs: list[_PlantInput] = []

    def control(step: SimulationStep, payload: object | None) -> _Command:
        del payload
        command = _Command(sequence=step.step_index)
        commands.append(command)
        return command

    def plant_input(
        step: SimulationStep, state: np.ndarray, held_command: object | None
    ) -> _PlantInput:
        del state
        assert isinstance(held_command, _Command)
        command_at_plant_update.append(held_command)
        value = _PlantInput(physics_step=step.step_index)
        produced_plant_inputs.append(value)
        return value

    def dynamics(
        step: SimulationStep, state: np.ndarray, held_plant_input: object | None
    ) -> np.ndarray:
        del step, state
        plant_inputs_seen.append(held_plant_input)
        return np.zeros(STATE_DIMENSION)

    clock = _clock(
        dt_physics_s=0.1,
        dt_control_s=0.2,
        dt_sensor_s=0.1,
        duration_s=0.3,
    )
    SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator()).run(
        initial_state=_initial_state(),
        hooks=SchedulerHooks(
            on_control=control,
            on_plant_input=plant_input,
            on_dynamics=dynamics,
        ),
    )

    assert commands == [_Command(sequence=0), _Command(sequence=2)]
    assert command_at_plant_update[0] is commands[0]
    assert command_at_plant_update[1] is commands[0]
    assert command_at_plant_update[2] is commands[1]
    assert len(produced_plant_inputs) == 3
    for physics_step, plant_value in enumerate(produced_plant_inputs):
        stage_group = plant_inputs_seen[physics_step * 4 : (physics_step + 1) * 4]
        assert all(value is plant_value for value in stage_group)


def test_plant_input_callback_receives_only_the_committed_state() -> None:
    committed_states: list[np.ndarray] = []

    def plant_input(
        step: SimulationStep, state: np.ndarray, command: object | None
    ) -> None:
        del step, command
        assert not state.flags.writeable
        committed_states.append(state.copy())

    def dynamics(
        step: SimulationStep, state: np.ndarray, plant_input_value: object | None
    ) -> np.ndarray:
        del step, state, plant_input_value
        derivative = np.zeros(STATE_DIMENSION)
        derivative[0] = 1.0
        return derivative

    clock = _clock(
        dt_physics_s=0.1,
        dt_control_s=0.1,
        dt_sensor_s=0.1,
        duration_s=0.2,
    )
    SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator()).run(
        initial_state=_initial_state(),
        hooks=SchedulerHooks(on_plant_input=plant_input, on_dynamics=dynamics),
    )

    np.testing.assert_allclose(
        [state[0] for state in committed_states], [0.0, 0.1], rtol=0.0, atol=1e-15
    )


def test_sensor_receives_only_committed_current_states() -> None:
    sampled_states: list[np.ndarray] = []
    stage_states: list[np.ndarray] = []

    def sensor(step: SimulationStep, current_state: np.ndarray) -> int:
        sampled_states.append(current_state.copy())
        assert not current_state.flags.writeable
        return step.step_index

    def dynamics(
        step: SimulationStep, state_under_test: np.ndarray, command: object | None
    ) -> np.ndarray:
        del step, command
        stage_states.append(state_under_test.copy())
        derivative = np.zeros(STATE_DIMENSION)
        derivative[0] = 1.0
        return derivative

    clock = _clock(
        dt_physics_s=0.1,
        dt_control_s=0.1,
        dt_sensor_s=0.1,
        duration_s=0.2,
    )
    outcomes = SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator()).run(
        initial_state=_initial_state(),
        hooks=SchedulerHooks(on_sensor=sensor, on_dynamics=dynamics),
    )

    np.testing.assert_allclose(
        [state[0] for state in sampled_states], [0.0, 0.1], rtol=0.0, atol=1e-15
    )
    assert outcomes[-1].state[0] == pytest.approx(0.2)
    stage_values = {round(float(state[0]), 12) for state in stage_states}
    assert 0.05 in stage_values and 0.15 in stage_values
    assert all(float(state[0]) not in (0.05, 0.15, 0.2) for state in sampled_states)


def test_discrete_callbacks_and_clock_advance_once_per_physics_step() -> None:
    calls = {"sensor": 0, "control": 0, "dynamics": 0}
    observed_clock_indices: list[int] = []
    clock = _clock()

    def sensor(step: SimulationStep, state: np.ndarray) -> None:
        del step, state
        calls["sensor"] += 1
        observed_clock_indices.append(clock.step_index)

    def control(step: SimulationStep, payload: object | None) -> None:
        del step, payload
        calls["control"] += 1
        observed_clock_indices.append(clock.step_index)

    def dynamics(
        step: SimulationStep, state: np.ndarray, command: object | None
    ) -> np.ndarray:
        del step, state, command
        calls["dynamics"] += 1
        observed_clock_indices.append(clock.step_index)
        return np.zeros(STATE_DIMENSION)

    outcomes = SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator()).run(
        initial_state=_initial_state(),
        hooks=SchedulerHooks(
            on_sensor=sensor,
            on_control=control,
            on_dynamics=dynamics,
        ),
    )

    assert calls == {"sensor": 1, "control": 1, "dynamics": 4}
    assert observed_clock_indices == [0, 0, 0, 0, 0, 0]
    assert len(outcomes) == 1
    assert clock.step_index == 1


@pytest.mark.parametrize(
    "callback_kind", ["sensor", "control", "plant_input", "dynamics"]
)
def test_callback_cannot_advance_simulation_clock(callback_kind: str) -> None:
    clock = _clock()

    def sensor(step: SimulationStep, state: np.ndarray) -> None:
        del step, state
        clock.advance()

    def control(step: SimulationStep, payload: object | None) -> None:
        del step, payload
        clock.advance()

    def plant_input(
        step: SimulationStep, state: np.ndarray, command: object | None
    ) -> None:
        del step, state, command
        clock.advance()

    def dynamics(
        step: SimulationStep, state: np.ndarray, command: object | None
    ) -> np.ndarray:
        del step, state, command
        if callback_kind == "dynamics":
            clock.advance()
        return np.zeros(STATE_DIMENSION)

    hooks = SchedulerHooks(
        on_sensor=sensor if callback_kind == "sensor" else None,
        on_control=control if callback_kind == "control" else None,
        on_plant_input=plant_input if callback_kind == "plant_input" else None,
        on_dynamics=dynamics,
    )
    with pytest.raises(ValueError, match="callbacks may not own simulation time"):
        SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator()).run(
            initial_state=_initial_state(),
            hooks=hooks,
        )


def test_clock_reset_replays_identical_scheduler_result() -> None:
    clock = _clock(duration_s=0.4)
    scheduler = SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator())

    def dynamics(
        step: SimulationStep, state: np.ndarray, command: object | None
    ) -> np.ndarray:
        del command
        derivative = np.zeros(STATE_DIMENSION)
        derivative[0] = state[0] + step.time_s + 1.0
        return derivative

    hooks = SchedulerHooks(on_dynamics=dynamics)
    first = scheduler.run(initial_state=_initial_state(), hooks=hooks)
    clock.reset()
    second = scheduler.run(initial_state=_initial_state(), hooks=hooks)

    assert len(first) == len(second)
    for first_outcome, second_outcome in zip(first, second, strict=True):
        np.testing.assert_array_equal(first_outcome.state, second_outcome.state)
        assert first_outcome.step == second_outcome.step


@pytest.mark.parametrize(
    "invalid_derivative",
    [np.zeros(3), np.full(STATE_DIMENSION, np.nan), np.full(STATE_DIMENSION, np.inf)],
)
def test_invalid_dynamics_derivative_fails_explicitly(
    invalid_derivative: np.ndarray,
) -> None:
    def dynamics(
        step: SimulationStep, state: np.ndarray, command: object | None
    ) -> np.ndarray:
        del step, state, command
        return invalid_derivative

    with pytest.raises(ValueError, match="derivative must"):
        SimulationScheduler(clock=_clock(), integrator=RungeKutta4Integrator()).run(
            initial_state=_initial_state(),
            hooks=SchedulerHooks(on_dynamics=dynamics),
        )
