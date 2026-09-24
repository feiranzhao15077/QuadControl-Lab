"""Committed sensor context and pure formal-plant acceleration contracts."""

from __future__ import annotations

import numpy as np
import pytest

from core.contracts.observation import ObservationSource
from core.mixer import rotor_positions_body_m
from core.params import QuadParams
from core.state import QuadState, stationary_state
from simulation.clock import SimulationClock, SimulationStep
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import EnvironmentForces, EnvironmentModelProtocol, NoDisturbance
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import (
    FirstOrderRotorModel,
    RotorCommand,
    RotorDynamicsSpec,
    RotorModelProtocol,
    RotorState,
    RotorStepResult,
)
from simulation.runner import (
    PlantAccelerationProvider,
    PlantInput,
    SensorContext,
    SimulationPlant,
)
from simulation.scheduler import CommittedState, SchedulerHooks, SimulationScheduler

pytestmark = pytest.mark.unit


class _CountingRotorModel:
    def __init__(self) -> None:
        self.delegate = FirstOrderRotorModel(spec=RotorDynamicsSpec())
        self.calls = 0

    @property
    def tau_m_s(self) -> float:
        return self.delegate.tau_m_s

    def step(
        self,
        *,
        command: RotorCommand,
        state: RotorState,
        params: QuadParams,
        dt_s: float,
    ) -> RotorStepResult:
        self.calls += 1
        return self.delegate.step(command=command, state=state, params=params, dt_s=dt_s)


def _plant(
    params: QuadParams,
    rotor_model: RotorModelProtocol,
    *,
    environment: EnvironmentModelProtocol | None = None,
) -> SimulationPlant:
    return SimulationPlant(
        params=params,
        rotor_model=rotor_model,
        initial_rotor_state=RotorState.at_rest(rotor_count=params.frame.rotor_count),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=RigidBodyDynamics(),
        environment=NoDisturbance() if environment is None else environment,
    )


def _committed_at_t0(state: QuadState, initial_input: PlantInput) -> CommittedState:
    captured: list[CommittedState] = []
    clock = SimulationClock(
        dt_physics_s=0.001,
        dt_control_s=0.001,
        dt_sensor_s=0.001,
        duration_s=0.001,
    )

    def sensor(step: SimulationStep, committed: CommittedState, previous: object) -> None:
        assert step.step_index == 0
        assert previous is initial_input
        captured.append(committed)

    def dynamics(
        step: SimulationStep, vector: np.ndarray, held: object | None
    ) -> np.ndarray:
        del step, vector, held
        return np.zeros(13)

    SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator()).run(
        initial_state=state.as_vector(),
        initial_plant_input=initial_input,
        hooks=SchedulerHooks(on_sensor_context=sensor, on_dynamics=dynamics),
    )
    return captured[0]


def test_t0_input_and_acceleration_are_pure_and_repeatable(params: QuadParams) -> None:
    rotor_model = _CountingRotorModel()
    plant = _plant(params, rotor_model)
    provider = PlantAccelerationProvider(plant=plant)
    state = stationary_state()
    before_state = state.as_vector()
    before_rotors = plant.rotor_state.rotor_speed_radps.copy()
    step = SimulationStep(step_index=0, time_s=0.0, dt_physics_s=0.001)

    initial_input = plant.initial_input()
    first = provider.evaluate(step=step, state=state, held_input=initial_input)
    second = provider.evaluate(step=step, state=state, held_input=initial_input)

    assert rotor_model.calls == 0
    np.testing.assert_array_equal(state.as_vector(), before_state)
    np.testing.assert_array_equal(plant.rotor_state.rotor_speed_radps, before_rotors)
    np.testing.assert_array_equal(first, second)
    with pytest.raises(ValueError):
        first.setflags(write=True)


def test_sensor_context_rejects_bad_source_and_copies_acceleration(
    params: QuadParams,
) -> None:
    plant = _plant(params, _CountingRotorModel())
    initial_input = plant.initial_input()
    original_state = stationary_state()
    committed = _committed_at_t0(original_state, initial_input)
    acceleration = np.zeros(3)
    context = SensorContext(
        time_s=0.0,
        physics_step_index=0,
        dt_physics_s=0.001,
        committed_state=committed,
        previous_held_plant_input=initial_input,
        acceleration_world_mps2=acceleration,
        source=ObservationSource.ESTIMATED,
    )
    acceleration[0] = 4.0
    assert context.acceleration_world_mps2[0] == 0.0
    assert context.state is not original_state
    assert context.previous_held_plant_input is not initial_input
    assert context.committed_state_step_index == 0
    assert context.held_input_step_index == -1
    assert context.source is ObservationSource.ESTIMATED
    with pytest.raises(ValueError):
        context.acceleration_world_mps2.setflags(write=True)
    with pytest.raises(ValueError):
        context.state.position_world_m.setflags(write=True)
    with pytest.raises(ValueError):
        context.previous_held_plant_input.rotor_step.state.rotor_speed_radps.setflags(
            write=True
        )
    with pytest.raises(ValueError):
        context.previous_held_plant_input.rotor_forces.thrust_N.setflags(write=True)
    with pytest.raises(ValueError):
        context.previous_held_plant_input.rotor_step.saturation.clamped_radps2.setflags(
            write=True
        )
    with pytest.raises(AttributeError):
        context.time_s = 1.0  # type: ignore[misc]
    with pytest.raises(ValueError, match="source"):
        SensorContext(
            time_s=0.0,
            physics_step_index=0,
            dt_physics_s=0.001,
            committed_state=committed,
            previous_held_plant_input=initial_input,
            acceleration_world_mps2=np.zeros(3),
            source=ObservationSource.IDEAL_BENCHMARK,
        )


def test_external_source_array_changes_do_not_change_context(params: QuadParams) -> None:
    plant = _plant(params, _CountingRotorModel())
    initial_input = plant.initial_input()
    initial_vector = stationary_state().as_vector()
    committed = _committed_at_t0(QuadState.from_vector(initial_vector), initial_input)
    context = PlantAccelerationProvider(plant=plant).context(
        step=SimulationStep(step_index=0, time_s=0.0, dt_physics_s=0.001),
        committed_state=committed,
        held_input=initial_input,
    )
    before = context.state.as_vector()
    before_thrust = context.previous_held_plant_input.rotor_forces.thrust_N.copy()
    initial_vector[0] = 100.0
    object.__setattr__(initial_input.rotor_forces, "thrust_N", np.ones_like(before_thrust))
    np.testing.assert_array_equal(context.state.as_vector(), before)
    np.testing.assert_array_equal(
        context.previous_held_plant_input.rotor_forces.thrust_N, before_thrust
    )


class _ImpureEnvironment:
    def __init__(self) -> None:
        self.calls = 0

    def forces(self, *, state: QuadState, time_s: float) -> EnvironmentForces:
        del state, time_s
        self.calls += 1
        return EnvironmentForces(force_world_N=np.zeros(3), torque_body_Nm=np.zeros(3))


def test_acceleration_provider_rejects_environment_with_side_effects(
    params: QuadParams,
) -> None:
    environment = _ImpureEnvironment()
    plant = _plant(params, _CountingRotorModel(), environment=environment)
    with pytest.raises(TypeError, match="NoDisturbance"):
        PlantAccelerationProvider(plant=plant)
    assert environment.calls == 0


def test_context_rejects_future_input_wrong_step_and_uncommitted_state(
    params: QuadParams,
) -> None:
    plant = _plant(params, _CountingRotorModel())
    provider = PlantAccelerationProvider(plant=plant)
    initial_input = plant.initial_input()
    committed = _committed_at_t0(stationary_state(), initial_input)
    step0 = SimulationStep(step_index=0, time_s=0.0, dt_physics_s=0.001)
    future_input = plant.advance_input(
        step0,
        stationary_state().as_vector(),
        RotorCommand(np.full(params.frame.rotor_count, 250000.0)),
    )
    with pytest.raises(ValueError, match="preceding physics step"):
        provider.context(step=step0, committed_state=committed, held_input=future_input)
    with pytest.raises(ValueError, match="committed state step"):
        provider.context(
            step=SimulationStep(step_index=1, time_s=0.001, dt_physics_s=0.001),
            committed_state=committed,
            held_input=future_input,
        )
    with pytest.raises(TypeError, match="scheduler committed state"):
        provider.context(
            step=step0,
            committed_state=stationary_state(),  # type: ignore[arg-type]
            held_input=initial_input,
        )
    with pytest.raises(ValueError, match="originate from the scheduler"):
        CommittedState(
            step_index=0,
            vector=stationary_state().as_vector(),
            _origin=object(),
        )


def test_context_sensor_sees_only_previous_input_before_current_control(
    params: QuadParams,
) -> None:
    rotor_model = _CountingRotorModel()
    plant = _plant(params, rotor_model)
    provider = PlantAccelerationProvider(plant=plant)
    initial_input = plant.initial_input()
    contexts: list[SensorContext] = []
    updated_inputs: list[object] = []
    events: list[tuple[str, int]] = []
    clock = SimulationClock(
        dt_physics_s=0.001,
        dt_control_s=0.001,
        dt_sensor_s=0.001,
        duration_s=0.002,
    )

    def sensor(step: SimulationStep, committed: CommittedState, previous: object) -> object:
        events.append(("sensor", step.step_index))
        assert not committed.vector.flags.writeable
        if step.step_index == 0:
            assert previous is initial_input
        else:
            assert previous is updated_inputs[0]
        assert isinstance(previous, PlantInput)
        context = provider.context(
            step=step,
            committed_state=committed,
            held_input=previous,
        )
        contexts.append(context)
        return context

    def control(step: SimulationStep, payload: object | None) -> RotorCommand:
        events.append(("control", step.step_index))
        assert payload is contexts[-1]
        return RotorCommand(
            rotor_speed_squared_radps2=np.full(params.frame.rotor_count, 250000.0)
        )

    def advance(step: SimulationStep, vector: np.ndarray, command: object | None) -> object:
        events.append(("plant", step.step_index))
        updated = plant.advance_input(step, vector, command)
        updated_inputs.append(updated)
        return updated

    SimulationScheduler(clock=clock, integrator=RungeKutta4Integrator()).run(
        initial_state=stationary_state().as_vector(),
        initial_plant_input=initial_input,
        hooks=SchedulerHooks(
            on_dynamics=plant.state_derivative,
            on_sensor_context=sensor,
            on_control=control,
            on_plant_input=advance,
        ),
    )

    assert events == [
        ("sensor", 0),
        ("control", 0),
        ("plant", 0),
        ("sensor", 1),
        ("control", 1),
        ("plant", 1),
    ]
    assert contexts[0].held_input_step_index == -1
    assert contexts[1].held_input_step_index == 0
    assert contexts[0].previous_held_plant_input is not initial_input
    assert contexts[1].previous_held_plant_input is not updated_inputs[0]
    assert all(
        context.previous_held_plant_input.source_step_index != index
        for index, context in enumerate(contexts)
    )
    assert rotor_model.calls == 2
    assert clock.step_index == 2


def test_existing_sensor_path_ignores_optional_initial_input() -> None:
    """The legacy benchmark sensor callback retains its original payload and order."""
    initial_state = stationary_state().as_vector()

    def run(initial_input: object | None) -> tuple[list[int], np.ndarray]:
        observed: list[int] = []
        clock = SimulationClock(
            dt_physics_s=0.001,
            dt_control_s=0.001,
            dt_sensor_s=0.001,
            duration_s=0.002,
        )

        def sensor(step: SimulationStep, vector: np.ndarray) -> object:
            assert not vector.flags.writeable
            observed.append(step.step_index)
            return step.step_index

        def derivative(
            step: SimulationStep, vector: np.ndarray, held: object | None
        ) -> np.ndarray:
            del step, vector, held
            return np.zeros(13)

        outcomes = SimulationScheduler(
            clock=clock, integrator=RungeKutta4Integrator()
        ).run(
            initial_state=initial_state,
            initial_plant_input=initial_input,
            hooks=SchedulerHooks(on_sensor=sensor, on_dynamics=derivative),
        )
        return observed, outcomes[-1].state

    baseline_events, baseline_state = run(None)
    explicit_events, explicit_state = run(object())
    assert baseline_events == explicit_events == [0, 1]
    np.testing.assert_array_equal(baseline_state, explicit_state)
