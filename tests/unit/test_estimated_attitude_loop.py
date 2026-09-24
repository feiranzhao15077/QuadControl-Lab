"""Short boundary checks for the formal ESTIMATED attitude source."""

from __future__ import annotations

import numpy as np
import pytest

from controllers import ControllerPipeline
from controllers.attitude import AttitudeController
from controllers.rate import RateController
from controllers.reference import AttitudeReference
from core.contracts import (
    ControllerObservation,
    FieldValidity,
    ObservationSource,
    ObservationValidity,
)
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import rotor_positions_body_m
from core.motor import hover_rotor_speed_radps
from core.params import QuadParams
from core.state import QuadState, stationary_state
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorContractError
from experiments.simulation.estimated_attitude_loop import (
    ESTIMATED_ATTITUDE_LOOP,
    EstimatedAttitudeLoopExperiment,
    EstimatedObservationGate,
    EstimatedObservationRejected,
)
from experiments.simulation.observation_inner_loop import AttitudeInnerLoopObservationPath
from simulation.clock import SimulationStep
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import NoDisturbance
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import (
    FirstOrderRotorModel,
    RotorCommand,
    RotorDynamicsSpec,
    RotorState,
)
from simulation.runner import SimulationPlant, SimulationRunner, SimulationSpec
from simulation.sensors import IdealImu

pytestmark = pytest.mark.unit
DT_S = 0.01


def _controller(params: QuadParams) -> ControllerPipeline:
    assert params.control.attitude is not None
    assert params.control.rate is not None
    return ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate,
            inertia_kgm2=inertia_tensor_body_kgm2(params),
            dt_control_s=DT_S,
        ),
    )


def _plant(params: QuadParams, *, hover: bool) -> SimulationPlant:
    speed = hover_rotor_speed_radps(params) if hover else 0.0
    return SimulationPlant(
        params=params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec()),
        initial_rotor_state=RotorState(
            rotor_speed_radps=np.full(params.frame.rotor_count, speed)
        ),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=RigidBodyDynamics(),
        environment=NoDisturbance(),
    )


def _reference() -> AttitudeReference:
    return AttitudeReference(q_ref_wb=np.array([1.0, 0.0, 0.0, 0.0]))


def _spec() -> SimulationSpec:
    return SimulationSpec(
        dt_physics_s=DT_S,
        dt_control_s=DT_S,
        dt_sensor_s=DT_S,
        duration_s=DT_S,
    )


def _experiment(
    params: QuadParams, *, hover: bool, controller: ControllerPipeline
) -> EstimatedAttitudeLoopExperiment:
    return EstimatedAttitudeLoopExperiment(
        runner=SimulationRunner(integrator=RungeKutta4Integrator()),
        plant=_plant(params, hover=hover),
        controller=controller,
        params=params,
        attitude_reference=_reference(),
        collective_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
        sensor=IdealImu(gravity_mps2=params.environment.gravity_mps2, random_seed=23),
        estimator=MinimalAttitudeEstimator(gravity_mps2=params.environment.gravity_mps2),
        random_seed=23,
    )


def _observation(
    *,
    source: ObservationSource = ObservationSource.ESTIMATED,
    sample_index: int = 0,
    timestamp: float = 0.0,
    attitude_valid: bool = True,
) -> ControllerObservation:
    return ControllerObservation(
        state=stationary_state(),
        timestamp=timestamp,
        sample_index=sample_index,
        validity=False,
        source=source,
        field_validity=ObservationValidity(
            position=FieldValidity.INVALID,
            velocity=FieldValidity.INVALID,
            attitude=(FieldValidity.VALID if attitude_valid else FieldValidity.INVALID),
            angular_velocity=FieldValidity.VALID,
        ),
    )


def test_estimated_source_reaches_existing_controller_without_plant_truth(
    params: QuadParams,
) -> None:
    controller = _controller(params)
    seen: list[QuadState] = []
    original_step = controller.step

    def capture(**kwargs):
        seen.append(kwargs["state"])
        return original_step(**kwargs)

    controller.step = capture  # type: ignore[method-assign]
    truth = stationary_state(altitude_m=2.0)
    result = _experiment(params, hover=True, controller=controller).run(
        spec=_spec(), initial_state=truth
    )

    assert result.mode == ESTIMATED_ATTITUDE_LOOP
    assert result.simulation.steps == 1
    assert len(result.controls) == len(result.observations) == 1
    assert result.observations[0].sample_index == 0
    assert result.observations[0].source is ObservationSource.ESTIMATED
    assert result.observations[0].validity is False
    assert result.accepted_views[0].field_validity.attitude is FieldValidity.VALID
    assert len(seen) == 1
    assert seen[0] is result.accepted_views[0].state
    assert seen[0] is not truth
    assert seen[0].position_world_m[2] != truth.position_world_m[2]
    assert result.contexts[0].state.position_world_m[2] == truth.position_world_m[2]


def test_ideal_observation_still_enters_existing_controller(params: QuadParams) -> None:
    path = AttitudeInnerLoopObservationPath(
        source=ObservationSource.IDEAL_BENCHMARK,
        controller=_controller(params),
        attitude_reference=_reference(),
        collective_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
        dt_control_s=DT_S,
    )
    result = path.step(state=stationary_state(), time_s=0.0)
    assert result.observation.source is ObservationSource.IDEAL_BENCHMARK
    assert result.observation.sample_index is None
    assert result.adapted.accepted
    assert result.control_step.step_index == 0


def test_gate_rejects_source_invalid_field_and_stale_sample() -> None:
    gate = EstimatedObservationGate(sensor_every_steps=2)
    at_sample = SimulationStep(step_index=0, time_s=0.0, dt_physics_s=DT_S)
    accepted = gate.accept(observation=_observation(), control_step=at_sample)
    assert accepted.source is ObservationSource.ESTIMATED
    still_fresh = gate.accept(
        observation=_observation(),
        control_step=SimulationStep(step_index=1, time_s=DT_S, dt_physics_s=DT_S),
    )
    assert still_fresh.source is ObservationSource.ESTIMATED

    with pytest.raises(EstimatedObservationRejected, match="source"):
        gate.accept(
            observation=_observation(source=ObservationSource.IDEAL_BENCHMARK),
            control_step=at_sample,
        )
    with pytest.raises(EstimatedObservationRejected, match="INVALID"):
        gate.accept(observation=_observation(attitude_valid=False), control_step=at_sample)
    with pytest.raises(EstimatedObservationRejected, match="stale"):
        gate.accept(
            observation=_observation(),
            control_step=SimulationStep(step_index=2, time_s=0.02, dt_physics_s=DT_S),
        )
    with pytest.raises(EstimatedObservationRejected, match="timestamp"):
        gate.accept(
            observation=_observation(timestamp=0.001), control_step=at_sample
        )
    with pytest.raises(EstimatedObservationRejected, match="future"):
        gate.accept(
            observation=_observation(sample_index=2, timestamp=0.02),
            control_step=at_sample,
        )


def test_initial_input_rejects_reused_plant(params: QuadParams) -> None:
    plant = _plant(params, hover=True)
    plant.advance_input(
        SimulationStep(step_index=0, time_s=0.0, dt_physics_s=DT_S),
        stationary_state().as_vector(),
        RotorCommand(np.full(params.frame.rotor_count, 250000.0)),
    )
    with pytest.raises(ValueError, match="fresh SimulationPlant"):
        plant.initial_input()


def test_estimator_failure_terminates_without_ideal_fallback(params: QuadParams) -> None:
    controller = _controller(params)
    experiment = _experiment(params, hover=False, controller=controller)
    with pytest.raises(EstimatorContractError, match="specific force norm"):
        experiment.run(spec=_spec(), initial_state=stationary_state())
    assert controller.step_count == 0


def test_unified_observation_fields_are_source_neutral() -> None:
    observation = _observation(sample_index=0)
    np.testing.assert_array_equal(observation.attitude, observation.state.attitude_wb)
    np.testing.assert_array_equal(
        observation.angular_velocity, observation.state.angular_velocity_body_radps
    )
    with pytest.raises(ValueError, match="sample_index"):
        _observation(sample_index=-1)
