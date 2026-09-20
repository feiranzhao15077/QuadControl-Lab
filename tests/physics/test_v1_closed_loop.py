"""Architecture and physics-boundary tests for the minimal V1 closed loop."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from controllers import ControllerPipeline
from controllers.attitude import AttitudeController
from controllers.pipeline import ControlStep
from controllers.rate import RateController
from controllers.reference import AttitudeCommand, AttitudeReference
from core.contracts import (
    ActuatorDecisionContext,
    ActuatorDecisionStatus,
    ObservationSource,
    V1ActuatorPolicy,
)
from core.contracts.observation import ControllerObservation
from core.contracts.observation_adapter import ObservationAdapter, ObservationAdapterResult
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import (
    AllocationFailure,
    AllocationFailureReason,
    Wrench,
    allocate,
    rotor_positions_body_m,
)
from core.params import QuadParams
from core.state import QuadState, stationary_state
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import NoDisturbance
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import (
    FirstOrderRotorModel,
    RotorCommand,
    RotorDynamicsSpec,
    RotorState,
)
from simulation.runner import (
    SimulationPlant,
    SimulationRunner,
    SimulationSpec,
    V1ClosedLoopRunner,
)
from tests.source_scan import executable_source

pytestmark = pytest.mark.physics

REPO_ROOT = Path(__file__).resolve().parents[2]
DT_PHYSICS_S = 0.001
DT_CONTROL_S = 0.01


def _controller(params: QuadParams) -> ControllerPipeline:
    assert params.control.attitude is not None
    assert params.control.rate is not None
    return ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate,
            inertia_kgm2=inertia_tensor_body_kgm2(params),
            dt_control_s=DT_CONTROL_S,
        ),
    )


def _plant(params: QuadParams) -> SimulationPlant:
    return SimulationPlant(
        params=params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.0)),
        initial_rotor_state=RotorState.at_rest(rotor_count=params.frame.rotor_count),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=RigidBodyDynamics(),
        environment=NoDisturbance(),
    )


def _spec(*, duration_s: float) -> SimulationSpec:
    return SimulationSpec(
        dt_physics_s=DT_PHYSICS_S,
        dt_control_s=DT_CONTROL_S,
        dt_sensor_s=DT_PHYSICS_S,
        duration_s=duration_s,
    )


def _assembly(
    params: QuadParams,
    *,
    controller: object | None = None,
    observation_adapter: object | None = None,
    allocator=allocate,
) -> V1ClosedLoopRunner:
    return V1ClosedLoopRunner(
        runner=SimulationRunner(integrator=RungeKutta4Integrator()),
        controller=_controller(params) if controller is None else controller,  # type: ignore[arg-type]
        plant=_plant(params),
        params=params,
        attitude_reference=AttitudeReference(
            q_ref_wb=np.array([1.0, 0.0, 0.0, 0.0])
        ),
        collective_thrust_N=(
            params.body.mass_kg * params.environment.gravity_mps2
        ),
        observation_factory=lambda state, timestamp: ControllerObservation(
            state=state,
            timestamp=timestamp,
            validity=True,
            source=ObservationSource.IDEAL_BENCHMARK,
        ),
        observation_adapter=(
            ObservationAdapter()
            if observation_adapter is None
            else observation_adapter  # type: ignore[arg-type]
        ),
        allocator=allocator,
        actuator_policy=V1ActuatorPolicy(
            command_factory=lambda values: RotorCommand(
                rotor_speed_squared_radps2=values
            )
        ),
        actuator_context_factory=lambda step_index, time_s: ActuatorDecisionContext(
            step_index=step_index,
            time_s=time_s,
        ),
    )


def test_single_step_closes_formal_attitude_control_chain(params: QuadParams) -> None:
    log = _assembly(params).run(
        spec=_spec(duration_s=DT_PHYSICS_S),
        initial_state=stationary_state(altitude_m=1.0),
        random_seed=17,
    )

    assert log.simulation.steps == 1
    assert len(log.observations) == 1
    assert len(log.controls) == 1
    assert len(log.actuators) == 1
    assert len(log.plant_steps) == 1
    assert log.actuators[0].decision.status is ActuatorDecisionStatus.ACCEPTED
    assert np.all(np.isfinite(log.simulation.final_state))


def test_multistep_simulation_time_is_strictly_increasing(params: QuadParams) -> None:
    log = _assembly(params).run(
        spec=_spec(duration_s=5 * DT_PHYSICS_S),
        initial_state=stationary_state(),
        random_seed=21,
    )

    assert log.simulation.is_time_monotonic
    assert np.all(np.diff(log.simulation.time_s) > 0.0)


def test_same_seed_and_initial_state_replay_bit_identically(params: QuadParams) -> None:
    def run_once():
        return _assembly(params).run(
            spec=_spec(duration_s=5 * DT_PHYSICS_S),
            initial_state=stationary_state(altitude_m=2.0),
            random_seed=314159,
        )

    first = run_once()
    second = run_once()

    np.testing.assert_array_equal(first.simulation.final_state, second.simulation.final_state)
    np.testing.assert_array_equal(
        np.array([item.state for item in first.simulation.outcomes]),
        np.array([item.state for item in second.simulation.outcomes]),
    )
    assert first.observations == second.observations
    assert [trace.decision.status for trace in first.actuators] == [
        trace.decision.status for trace in second.actuators
    ]


class _FailOnSecondAllocation:
    def __init__(self) -> None:
        self.calls = 0

    def __call__(self, *, requested_wrench: Wrench, params: QuadParams):
        self.calls += 1
        if self.calls == 1:
            return allocate(requested_wrench=requested_wrench, params=params)
        return AllocationFailure(
            requested_wrench=requested_wrench,
            raw_allocation_n0=np.full(params.frame.rotor_count, -1.0),
            violation_index=(0,),
            failure_reason=AllocationFailureReason.NEGATIVE_COMPONENT,
        )


def test_allocation_failure_triggers_hold_last_policy(params: QuadParams) -> None:
    scripted_allocator = _FailOnSecondAllocation()
    log = _assembly(params, allocator=scripted_allocator).run(
        spec=_spec(duration_s=2 * DT_CONTROL_S),
        initial_state=stationary_state(),
        random_seed=8,
    )

    assert [trace.decision.status for trace in log.actuators] == [
        ActuatorDecisionStatus.ACCEPTED,
        ActuatorDecisionStatus.HOLD,
    ]
    assert isinstance(log.actuators[1].allocation_outcome, AllocationFailure)
    assert log.actuators[1].decision.command is log.actuators[0].decision.command
    assert log.actuators[1].decision.reason is not None


def test_observation_source_is_explicit_and_traceable(params: QuadParams) -> None:
    log = _assembly(params).run(
        spec=_spec(duration_s=3 * DT_PHYSICS_S),
        initial_state=stationary_state(),
        random_seed=4,
    )

    assert log.observations
    assert all(
        trace.source == ObservationSource.IDEAL_BENCHMARK.value
        for trace in log.observations
    )
    assert ("observation_source", "IDEAL_BENCHMARK") in log.simulation.metadata


class _ReplacingAdapter:
    def __init__(self, replacement: QuadState) -> None:
        self.replacement = replacement
        self.received: ControllerObservation | None = None

    def adapt(self, observation: ControllerObservation) -> ObservationAdapterResult:
        self.received = observation
        return ObservationAdapterResult(
            controller_state=self.replacement,
            timestamp=observation.timestamp,
            validity=observation.validity,
            source=observation.source,
        )


class _RecordingController:
    dt_control_s = DT_CONTROL_S

    def __init__(self, wrench: Wrench) -> None:
        self.received_state: QuadState | None = None
        self._wrench = wrench

    def step(self, *, state, reference, total_thrust_N, dt_control_s, feedback=None):
        del reference, total_thrust_N, feedback
        self.received_state = state
        return ControlStep(
            step_index=0,
            dt_control_s=dt_control_s,
            command=AttitudeCommand(omega_ref_body_radps=np.zeros(3)),
            wrench=self._wrench,
            feedback_step_index=None,
            attitude_saturated=(),
            rate_saturated=(),
        )


def test_controller_receives_adapter_output_not_implicit_truth(params: QuadParams) -> None:
    replacement = stationary_state(altitude_m=9.0)
    adapter = _ReplacingAdapter(replacement)
    controller = _RecordingController(
        Wrench(
            total_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
            torque_body_Nm=np.zeros(3),
        )
    )

    _assembly(
        params,
        controller=controller,
        observation_adapter=adapter,
    ).run(
        spec=_spec(duration_s=DT_PHYSICS_S),
        initial_state=stationary_state(altitude_m=1.0),
        random_seed=2,
    )

    assert adapter.received is not None
    assert adapter.received.source is ObservationSource.IDEAL_BENCHMARK
    assert controller.received_state is replacement
    assert not np.array_equal(
        controller.received_state.position_world_m,
        adapter.received.state.position_world_m,
    )


def test_runner_contains_assembly_not_physics_formulas() -> None:
    code = executable_source(REPO_ROOT / "simulation" / "runner" / "closed_loop.py")

    forbidden_physics = (
        "np.cross",
        "thrust_coefficient",
        "torque_coefficient",
        "inertia_kgm2",
        "gravity_mps2",
        "quaternion_derivative",
        "rotor_forces(",
    )
    assert all(token not in code for token in forbidden_physics)
    assert "controllers.position" not in code
    assert "controllers.altitude" not in code
    assert "estimator" not in code
