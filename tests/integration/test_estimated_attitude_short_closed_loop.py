"""A few formal plant steps to verify ESTIMATED feedback wiring, not flight quality."""

from __future__ import annotations

import numpy as np
import pytest

from controllers import ControllerPipeline
from controllers.attitude import AttitudeController
from controllers.rate import RateController
from controllers.reference import AttitudeReference
from core.contracts import ImuMeasurement, ObservationSource
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import rotor_positions_body_m
from core.motor import hover_rotor_speed_radps
from core.params import QuadParams
from core.state import QuadState, stationary_state
from core.state.quaternion import quaternion_from_euler_zyx
from estimation.attitude import MinimalAttitudeEstimator
from estimation.model import EstimatorContractError
from experiments.simulation import estimated_attitude_loop as estimated_module
from experiments.simulation.estimated_attitude_loop import EstimatedAttitudeLoopExperiment
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import NoDisturbance
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel, RotorCommand, RotorDynamicsSpec, RotorState
from simulation.runner import SimulationPlant, SimulationRunner, SimulationSpec
from simulation.sensors import IdealImu

pytestmark = pytest.mark.physics

DT_S = 0.01
STEPS = 4
SEED = 23


def _assembly(
    params: QuadParams, *, hover: bool = True
) -> tuple[EstimatedAttitudeLoopExperiment, SimulationPlant, ControllerPipeline, IdealImu]:
    assert params.control.attitude is not None
    assert params.control.rate is not None
    controller = ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate,
            inertia_kgm2=inertia_tensor_body_kgm2(params),
            dt_control_s=DT_S,
        ),
    )
    initial_speed = hover_rotor_speed_radps(params) if hover else 0.0
    plant = SimulationPlant(
        params=params,
        rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec()),
        initial_rotor_state=RotorState(
            rotor_speed_radps=np.full(params.frame.rotor_count, initial_speed)
        ),
        rotor_positions_body_m=rotor_positions_body_m(params),
        dynamics=RigidBodyDynamics(),
        environment=NoDisturbance(),
    )
    sensor = IdealImu(gravity_mps2=params.environment.gravity_mps2, random_seed=SEED)
    experiment = EstimatedAttitudeLoopExperiment(
        runner=SimulationRunner(integrator=RungeKutta4Integrator()),
        plant=plant,
        controller=controller,
        params=params,
        attitude_reference=AttitudeReference(q_ref_wb=np.array([1.0, 0.0, 0.0, 0.0])),
        collective_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
        sensor=sensor,
        estimator=MinimalAttitudeEstimator(gravity_mps2=params.environment.gravity_mps2),
        random_seed=SEED,
    )
    return experiment, plant, controller, sensor


def _spec(*, steps: int = STEPS) -> SimulationSpec:
    return SimulationSpec(
        dt_physics_s=DT_S,
        dt_control_s=DT_S,
        dt_sensor_s=DT_S,
        duration_s=steps * DT_S,
    )


def test_estimated_source_drives_each_short_formal_plant_step(
    params: QuadParams, monkeypatch: pytest.MonkeyPatch
) -> None:
    experiment, plant, controller, _ = _assembly(params)
    controller_inputs: list[QuadState] = []
    commands: list[RotorCommand] = []
    mixer_calls: list[object] = []
    original_control = controller.step
    original_advance = plant.advance_input
    original_allocate = estimated_module.allocate

    def capture_control(**kwargs):
        controller_inputs.append(kwargs["state"])
        return original_control(**kwargs)

    def capture_advance(step, state, command):
        assert isinstance(command, RotorCommand)
        commands.append(command)
        return original_advance(step, state, command)

    def capture_allocate(**kwargs):
        mixer_calls.append(kwargs["requested_wrench"])
        return original_allocate(**kwargs)

    monkeypatch.setattr(controller, "step", capture_control)
    monkeypatch.setattr(plant, "advance_input", capture_advance)
    monkeypatch.setattr(estimated_module, "allocate", capture_allocate)

    initial = stationary_state(altitude_m=2.0)
    result = experiment.run(spec=_spec(), initial_state=initial)

    assert result.simulation.steps == STEPS
    assert len(result.observations) == len(result.accepted_views) == STEPS
    assert len(controller_inputs) == len(mixer_calls) == len(commands) == STEPS
    assert controller.step_count == STEPS
    for index, (observation, view, controller_input, context, outcome) in enumerate(
        zip(
            result.observations,
            result.accepted_views,
            controller_inputs,
            result.contexts,
            result.simulation.outcomes,
            strict=True,
        )
    ):
        # The view is the controller's actual input; its source must be ESTIMATED.
        assert observation.source is view.source is ObservationSource.ESTIMATED
        assert controller_input is view.state
        assert observation.sample_index == context.physics_step_index == index
        assert observation.timestamp == context.time_s == index * DT_S
        assert outcome.step.step_index == index
        assert outcome.sampled and outcome.controlled
        assert context.committed_state_step_index == index
        assert context.held_input_step_index == index - 1
        assert np.all(np.isfinite(controller_input.as_vector()))
        assert np.all(np.isfinite(outcome.state))
        assert np.all(np.isfinite(commands[index].rotor_speed_squared_radps2))

    assert np.all(np.isfinite(result.simulation.final_state))
    assert not np.array_equal(result.simulation.final_state, initial.as_vector())


def test_changed_plant_truth_cannot_change_fixed_imu_controller_observation(
    params: QuadParams, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Legitimate SensorContext must contain the actual committed truth in each run.
    # Inject the same IMU measurement at the sensor boundary to isolate the path after it.
    def run_with_truth(truth: QuadState):
        experiment, _, controller, sensor = _assembly(params)
        controller_inputs: list[QuadState] = []
        measurements: list[ImuMeasurement] = []
        original_control = controller.step

        def fixed_sample(*, state, time_s, acceleration_world_mps2):
            measurement = ImuMeasurement(
                time_s=time_s,
                angular_velocity_body_radps=np.zeros(3),
                specific_force_body_mps2=np.array([0.0, 0.0, params.environment.gravity_mps2]),
            )
            measurements.append(measurement)
            return measurement

        def capture_control(**kwargs):
            controller_inputs.append(kwargs["state"])
            return original_control(**kwargs)

        monkeypatch.setattr(sensor, "sample", fixed_sample)
        monkeypatch.setattr(controller, "step", capture_control)
        result = experiment.run(spec=_spec(steps=2), initial_state=truth)
        return result, measurements, controller_inputs

    level = stationary_state(altitude_m=2.0)
    rolled = QuadState(
        position_world_m=level.position_world_m,
        velocity_world_mps=level.velocity_world_mps,
        attitude_wb=quaternion_from_euler_zyx(np.deg2rad(10.0), 0.0, 0.0),
        angular_velocity_body_radps=level.angular_velocity_body_radps,
    )
    normal, normal_imu, normal_inputs = run_with_truth(level)
    changed, changed_imu, changed_inputs = run_with_truth(rolled)

    assert not np.array_equal(
        normal.contexts[0].state.attitude_wb,
        changed.contexts[0].state.attitude_wb,
    )
    assert len(normal_imu) == len(changed_imu) == len(normal_inputs) == len(changed_inputs) == 2
    for left_imu, right_imu, left_observation, right_observation, left_input, right_input in zip(
        normal_imu,
        changed_imu,
        normal.observations,
        changed.observations,
        normal_inputs,
        changed_inputs,
        strict=True,
    ):
        assert left_imu.time_s == right_imu.time_s
        np.testing.assert_array_equal(
            left_imu.angular_velocity_body_radps,
            right_imu.angular_velocity_body_radps,
        )
        np.testing.assert_array_equal(
            left_imu.specific_force_body_mps2,
            right_imu.specific_force_body_mps2,
        )
        assert left_observation.source is right_observation.source is ObservationSource.ESTIMATED
        np.testing.assert_array_equal(
            left_observation.state.as_vector(),
            right_observation.state.as_vector(),
        )
        np.testing.assert_array_equal(left_input.as_vector(), right_input.as_vector())


def test_short_estimated_run_replays_deterministically(params: QuadParams) -> None:
    first = _assembly(params)[0].run(spec=_spec(), initial_state=stationary_state(altitude_m=2.0))
    second = _assembly(params)[0].run(spec=_spec(), initial_state=stationary_state(altitude_m=2.0))

    assert len(first.observations) == len(second.observations) == STEPS
    for left, right in zip(first.observations, second.observations, strict=True):
        assert (left.source, left.timestamp, left.sample_index) == (
            right.source, right.timestamp, right.sample_index
        )
        np.testing.assert_array_equal(left.state.as_vector(), right.state.as_vector())
    for left, right in zip(first.simulation.outcomes, second.simulation.outcomes, strict=True):
        assert left.step == right.step
        np.testing.assert_array_equal(left.state, right.state)


def test_estimated_sensor_failure_aborts_before_control_without_fallback(
    params: QuadParams,
) -> None:
    experiment, plant, controller, _ = _assembly(params, hover=False)
    with pytest.raises(EstimatorContractError, match="specific force norm"):
        experiment.run(spec=_spec(), initial_state=stationary_state())
    assert controller.step_count == 0
    assert plant.rotor_state.rotor_speed_squared_radps2.sum() == 0.0
