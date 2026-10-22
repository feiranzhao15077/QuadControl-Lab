"""Visualize the existing fixed-reference formal plant, explicitly truth-backed.

This is a new development experiment, not a regenerated frozen paired result and
not an autonomous navigation demo. All physics and control laws are reused.
"""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path

import numpy as np

from controllers import ControllerPipeline
from controllers.attitude import AttitudeController
from controllers.rate import RateController
from controllers.reference import AttitudeReference
from core.contracts import (
    ActuatorDecisionContext,
    ControllerObservation,
    ObservationSource,
    V1ActuatorPolicy,
)
from core.contracts.observation_adapter import ObservationAdapter
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import allocate, rotor_positions_body_m
from core.motor import hover_rotor_speed_squared_radps2
from core.params import load_params, load_simulation_params
from core.state import quaternion_from_euler_zyx, stationary_state
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import NoDisturbance
from simulation.integrator import RungeKutta4Integrator
from simulation.motors import FirstOrderRotorModel, RotorCommand, RotorDynamicsSpec, RotorState
from simulation.runner import SimulationPlant, SimulationRunner, SimulationSpec, V1ClosedLoopRunner
from simulation.scheduler import StepOutcome
from visualization.protocol import PoseSample

ROOT = Path(__file__).resolve().parents[2]


def run_live_benchmark(
    *, on_sample: Callable[[PoseSample], None], duration_s: float = 10.0,
    attitude_step: bool = False,
) -> np.ndarray:
    params = load_params(ROOT / "configs/quad_params.yaml")
    settings = load_simulation_params(ROOT / "configs/simulation_params.yaml")
    assert params.control.attitude is not None and params.control.rate is not None
    period = 1.0 / settings.control_rate_hz

    def committed(outcome: StepOutcome) -> None:
        vector = outcome.state
        index = outcome.step.step_index + 1
        on_sample(PoseSample(
            state_index=index, sim_time_s=index * settings.dt_physics_s,
            position_enu_m=tuple(vector[:3]), velocity_enu_mps=tuple(vector[3:6]),
            attitude_wxyz=tuple(vector[6:10]), angular_velocity_flu_radps=tuple(vector[10:]),
            observation_source="IDEAL_BENCHMARK",
        ))

    controller = ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate, inertia_kgm2=inertia_tensor_body_kgm2(params),
            dt_control_s=period,
        ),
    )
    plant = SimulationPlant(
        params=params, rotor_model=FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.0)),
        initial_rotor_state=RotorState.from_command(RotorCommand(np.full(
            params.frame.rotor_count, hover_rotor_speed_squared_radps2(params),
        ))),
        rotor_positions_body_m=rotor_positions_body_m(params), dynamics=RigidBodyDynamics(),
        environment=NoDisturbance(),
    )
    experiment = V1ClosedLoopRunner(
        runner=SimulationRunner(integrator=RungeKutta4Integrator(), on_commit=committed),
        controller=controller, plant=plant, params=params,
        attitude_reference=AttitudeReference(q_ref_wb=quaternion_from_euler_zyx(
            np.deg2rad(10.0) if attitude_step else 0.0, 0.0, 0.0,
        )),
        collective_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
        observation_factory=lambda state, timestamp: ControllerObservation(
            state=state, timestamp=timestamp, validity=True,
            source=ObservationSource.IDEAL_BENCHMARK,
        ),
        observation_adapter=ObservationAdapter(), allocator=allocate,
        actuator_policy=V1ActuatorPolicy(command_factory=lambda values: RotorCommand(values)),
        actuator_context_factory=lambda step_index, time_s: ActuatorDecisionContext(
            step_index=step_index, time_s=time_s,
        ),
    )
    log = experiment.run(
        spec=SimulationSpec(
            dt_physics_s=settings.dt_physics_s, dt_control_s=period,
            dt_sensor_s=period, duration_s=duration_s,
        ),
        initial_state=stationary_state(altitude_m=1.0), random_seed=settings.random_seed,
    )
    return np.stack([outcome.state for outcome in log.simulation.outcomes])
