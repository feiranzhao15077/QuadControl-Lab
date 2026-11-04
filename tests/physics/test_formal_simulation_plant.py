"""Physics tests for the formal actuator-to-state plant assembly."""

from __future__ import annotations

import numpy as np
import pytest

from core.mixer import rotor_positions_body_m
from core.motor import hover_rotor_speed_squared_radps2
from core.params import QuadParams
from core.state import QuadState, stationary_state
from simulation.clock import SimulationClock
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import EnvironmentForces, EnvironmentModelProtocol, NoDisturbance
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import (
    FirstOrderRotorModel,
    RotorCommand,
    RotorDynamicsSpec,
    RotorState,
)
from simulation.runner import SimulationPlant, SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks

pytestmark = pytest.mark.physics


def _plant(
    params: QuadParams,
    *,
    rotor_model: FirstOrderRotorModel,
    initial_rotor_state: RotorState,
    environment: EnvironmentModelProtocol | None = None,
    prepared_rotor_wrench: bool = False,
) -> SimulationPlant:
    return SimulationPlant(
        params=params,
        rotor_model=rotor_model,
        initial_rotor_state=initial_rotor_state,
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=RigidBodyDynamics(),
        environment=NoDisturbance() if environment is None else environment,
        prepared_rotor_wrench=prepared_rotor_wrench,
    )


def _run(
    *,
    plant: SimulationPlant,
    command: RotorCommand,
    initial_state: QuadState,
    duration_s: float,
    dt_s: float = 0.001,
):
    hooks = SchedulerHooks(
        on_control=lambda step, payload: command,
        on_plant_input=plant.advance_input,
        on_dynamics=plant.state_derivative,
    )
    return SimulationRunner(integrator=RungeKutta4Integrator()).run(
        spec=SimulationSpec(
            dt_physics_s=dt_s,
            dt_control_s=dt_s,
            dt_sensor_s=dt_s,
            duration_s=duration_s,
        ),
        initial_state=initial_state.as_vector(),
        hooks=hooks,
    )


def test_quasi_static_hover_remains_a_formal_plant_equilibrium(params: QuadParams) -> None:
    hover_n = hover_rotor_speed_squared_radps2(params)
    command = RotorCommand(
        rotor_speed_squared_radps2=np.full(params.frame.rotor_count, hover_n)
    )
    rotor_state = RotorState.from_command(command)
    plant = _plant(
        params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.0)),
        initial_rotor_state=rotor_state,
    )
    initial = stationary_state(altitude_m=3.0)

    log = _run(
        plant=plant,
        command=command,
        initial_state=initial,
        duration_s=0.01,
    )

    np.testing.assert_allclose(log.final_state, initial.as_vector(), rtol=0.0, atol=1e-12)


def test_dynamic_rotor_state_advances_once_not_once_per_rk4_stage(
    params: QuadParams,
) -> None:
    initial_speed = 100.0
    command_speed = 400.0
    dt_s = 0.001
    tau_s = 0.01
    steps = 3
    initial_rotors = RotorState(
        rotor_speed_radps=np.full(params.frame.rotor_count, initial_speed)
    )
    command = RotorCommand(
        rotor_speed_squared_radps2=np.full(params.frame.rotor_count, command_speed**2)
    )
    plant = _plant(
        params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=tau_s)),
        initial_rotor_state=initial_rotors,
    )

    _run(
        plant=plant,
        command=command,
        initial_state=stationary_state(),
        duration_s=steps * dt_s,
        dt_s=dt_s,
    )

    expected = command_speed + (1.0 - dt_s / tau_s) ** steps * (
        initial_speed - command_speed
    )
    np.testing.assert_allclose(
        plant.rotor_state.rotor_speed_radps,
        np.full(params.frame.rotor_count, expected),
        rtol=0.0,
        atol=1e-12,
    )


class _RecordingEnvironment:
    def __init__(self) -> None:
        self.stage_states: list[np.ndarray] = []
        self.times: list[float] = []

    def forces(self, *, state: QuadState, time_s: float) -> EnvironmentForces:
        self.stage_states.append(state.as_vector())
        self.times.append(time_s)
        return EnvironmentForces(
            force_world_N=np.zeros(3),
            torque_body_Nm=np.zeros(3),
        )


@pytest.mark.parametrize("prepared_rotor_wrench", [False, True])
def test_environment_evaluates_each_rk4_stage_under_one_held_actuator_input(
    params: QuadParams, prepared_rotor_wrench: bool,
) -> None:
    recorder = _RecordingEnvironment()
    command = RotorCommand(
        rotor_speed_squared_radps2=np.zeros(params.frame.rotor_count)
    )
    plant = _plant(
        params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec()),
        initial_rotor_state=RotorState.at_rest(rotor_count=params.frame.rotor_count),
        environment=recorder,
        prepared_rotor_wrench=prepared_rotor_wrench,
    )

    _run(
        plant=plant,
        command=command,
        initial_state=stationary_state(),
        duration_s=0.001,
    )

    assert len(recorder.stage_states) == 4
    assert recorder.times == [0.0, 0.0, 0.0, 0.0]
    stage_vertical_velocities = [state[5] for state in recorder.stage_states]
    assert len(set(stage_vertical_velocities)) > 1


def test_prepared_rotor_wrench_preserves_state_dependent_disturbance(params: QuadParams):
    class Environment:
        def forces(self, *, state, time_s):
            return EnvironmentForces(
                force_world_N=state.velocity_world_mps * -.1,
                torque_body_Nm=np.array([time_s, -0., 0.]),
            )

    command = RotorCommand(
        rotor_speed_squared_radps2=np.full(params.frame.rotor_count,
                                           hover_rotor_speed_squared_radps2(params))
    )
    results = []
    for prepared in (False, True):
        plant = _plant(
            params,
            rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec()),
            initial_rotor_state=RotorState.at_rest(rotor_count=params.frame.rotor_count),
            environment=Environment(), prepared_rotor_wrench=prepared,
        )
        log = _run(plant=plant, command=command, initial_state=stationary_state(), duration_s=.01)
        results.append(b"".join(outcome.state.tobytes() for outcome in log.outcomes))
    assert results[0] == results[1]


def test_shared_stage_preserves_derivative_and_owns_immutable_rotation(params: QuadParams):
    plant = _plant(
        params, rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec()),
        initial_rotor_state=RotorState.at_rest(rotor_count=params.frame.rotor_count),
        prepared_rotor_wrench=True,
    )
    step = SimulationClock(
        dt_physics_s=.001, dt_control_s=.01, dt_sensor_s=.005, duration_s=.01,
    ).current_step()
    held = plant.initial_input()
    vector = np.array([1., 2., 3., .1, .2, .3, 1., .00001, 0., 0., .5, -.2, .1])
    ordinary = plant.state_derivative(step, vector, held)
    derivative, shared = plant.derivative_and_stage(step, vector, held)
    assert ordinary.tobytes() == derivative.tobytes()
    assert shared.rotation_wb.tobytes() == QuadState.from_vector(vector).rotation_wb.tobytes()
    assert shared.rotation_wb is shared.rotation_wb
    with pytest.raises(ValueError):
        shared.rotation_wb.setflags(write=True)
    vector[6] = 0.
    assert shared.attitude_wb[0] == 1.


def test_reconstructed_plant_replays_bit_identical_trajectory(params: QuadParams) -> None:
    hover_n = hover_rotor_speed_squared_radps2(params)
    command = RotorCommand(
        rotor_speed_squared_radps2=np.array(
            [hover_n * 1.01, hover_n * 0.99, hover_n * 0.99, hover_n * 1.01]
        )
    )

    def run_once() -> np.ndarray:
        plant = _plant(
            params,
            rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec()),
            initial_rotor_state=RotorState.from_command(command),
        )
        log = _run(
            plant=plant,
            command=command,
            initial_state=stationary_state(),
            duration_s=0.005,
        )
        return np.array([outcome.state for outcome in log.outcomes])

    np.testing.assert_array_equal(run_once(), run_once())
