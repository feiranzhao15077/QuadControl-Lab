"""Configuration parity checks only; neither experiment arm is run here."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest

from core.contracts import ObservationSource, V1ActuatorPolicy
from core.mixer import allocate
from core.params import QuadParams, SimulationParams
from core.state import stationary_state
from experiments.simulation.baseline import BaselineScenario
from experiments.simulation.estimated_attitude_loop import EstimatedAttitudeLoopExperiment
from experiments.simulation.paired_configuration import (
    PairedExperimentConfig,
    assert_pair_parity,
    build_initial_state,
    build_paired_experiments,
    load_paired_config,
)
from simulation.environment import NoDisturbance
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import V1ClosedLoopRunner

pytestmark = pytest.mark.unit


def test_both_arms_load_one_existing_configuration() -> None:
    config = load_paired_config(scenario=BaselineScenario.HOVER)
    ideal, estimated = build_paired_experiments(config)

    assert ideal.config is estimated.config is config
    assert ideal.source is ObservationSource.IDEAL_BENCHMARK
    assert estimated.source is ObservationSource.ESTIMATED
    assert isinstance(ideal.runner, V1ClosedLoopRunner)
    assert isinstance(estimated.runner, EstimatedAttitudeLoopExperiment)
    assert ideal.plant is not estimated.plant
    assert ideal.controller is not estimated.controller
    assert ideal.plant._params is estimated.plant._params is config.params
    assert ideal.spec is estimated.spec
    assert ideal.spec.dt_physics_s == config.simulation_params.dt_physics_s
    assert ideal.spec.dt_control_s == 1.0 / config.simulation_params.control_rate_hz
    assert ideal.spec.dt_sensor_s == ideal.spec.dt_control_s
    assert ideal.spec.duration_s == config.simulation_params.duration_s
    assert ideal.seed == estimated.seed == config.simulation_params.random_seed


def test_shared_initial_state_plant_controller_actuator_and_reference(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    config = PairedExperimentConfig(
        params=params,
        simulation_params=simulation_params,
        scenario=BaselineScenario.ATTITUDE_STEP,
    )
    ideal, estimated = build_paired_experiments(config)
    assert isinstance(ideal.runner, V1ClosedLoopRunner)
    assert isinstance(estimated.runner, EstimatedAttitudeLoopExperiment)

    assert ideal.initial_state is estimated.initial_state
    np.testing.assert_array_equal(
        ideal.initial_state.as_vector(), build_initial_state(config).as_vector()
    )
    assert ideal.reference is estimated.reference
    assert ideal.controller.dt_control_s == estimated.controller.dt_control_s
    np.testing.assert_array_equal(
        ideal.controller._attitude._kp, estimated.controller._attitude._kp
    )
    np.testing.assert_array_equal(ideal.controller._rate._kp, estimated.controller._rate._kp)
    np.testing.assert_array_equal(ideal.controller._rate._ki, estimated.controller._rate._ki)
    np.testing.assert_array_equal(ideal.controller._rate._kd, estimated.controller._rate._kd)
    np.testing.assert_array_equal(
        ideal.plant.rotor_state.rotor_speed_radps,
        estimated.plant.rotor_state.rotor_speed_radps,
    )
    assert ideal.plant._rotor_model.tau_m_s == estimated.plant._rotor_model.tau_m_s == 0.0
    assert type(ideal.plant._environment) is type(estimated.plant._environment) is NoDisturbance
    assert ideal.runner._allocator is allocate
    assert type(ideal.runner._policy) is type(estimated.runner._policy) is V1ActuatorPolicy
    ideal_integrator = ideal.runner._runner._integrator
    estimated_integrator = estimated.runner._runner._integrator
    assert isinstance(ideal_integrator, RungeKutta4Integrator)
    assert isinstance(estimated_integrator, RungeKutta4Integrator)
    assert (
        ideal_integrator.renormalise_quaternion
        == estimated_integrator.renormalise_quaternion
        == simulation_params.renormalise_quaternion
    )
    assert ideal.controller.step_count == estimated.controller.step_count == 0
    assert_pair_parity(ideal, estimated)


def test_mismatched_time_seed_state_or_source_fails_before_run(
    params: QuadParams, simulation_params: SimulationParams
) -> None:
    config = PairedExperimentConfig(
        params=params,
        simulation_params=simulation_params,
        scenario=BaselineScenario.HOVER,
    )
    ideal, estimated = build_paired_experiments(config)

    with pytest.raises(ValueError, match="timestep and horizon"):
        assert_pair_parity(ideal, replace(estimated, spec=replace(estimated.spec, duration_s=0.02)))
    with pytest.raises(ValueError, match="random seed"):
        assert_pair_parity(ideal, replace(estimated, seed=estimated.seed + 1))
    with pytest.raises(ValueError, match="initial state"):
        assert_pair_parity(
            ideal,
            replace(estimated, initial_state=stationary_state(altitude_m=2.0)),
        )
    with pytest.raises(ValueError, match="second arm"):
        assert_pair_parity(ideal, replace(estimated, source=ObservationSource.IDEAL_BENCHMARK))
    assert ideal.controller.step_count == estimated.controller.step_count == 0
