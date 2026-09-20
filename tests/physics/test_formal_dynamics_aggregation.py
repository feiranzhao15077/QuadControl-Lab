"""Cross-layer physics contracts for the formal dynamics aggregator."""

from __future__ import annotations

import numpy as np
import pytest

from core.dynamics import hover_collective_thrust_N, state_derivative
from core.mixer import rotor_positions_body_m, wrench_from_rotor_speed_squared
from core.motor import hover_rotor_speed_squared_radps2, rotor_forces
from core.params import QuadParams
from core.state import QuadState, stationary_state
from simulation.dynamics import RigidBodyDynamics
from simulation.environment import EnvironmentForces, NoDisturbance

pytestmark = pytest.mark.physics


def test_rotor_aggregation_matches_frozen_forward_wrench_map(params: QuadParams) -> None:
    rotor_speed_squared = np.array([170000.0, 220000.0, 260000.0, 310000.0])
    expected = wrench_from_rotor_speed_squared(rotor_speed_squared, params)
    aggregate = RigidBodyDynamics().aggregate_wrench(
        rotor_forces=rotor_forces(rotor_speed_squared, params),
        rotor_positions_body_m=rotor_positions_body_m(params),
        environment=NoDisturbance().forces(state=stationary_state(), time_s=0.0),
    )

    assert aggregate.total_thrust_N == pytest.approx(expected.total_thrust_N, rel=1e-15)
    np.testing.assert_allclose(
        aggregate.torque_body_Nm,
        expected.torque_body_Nm,
        rtol=1e-15,
        atol=1e-15,
    )


def test_hover_rotor_state_produces_zero_rigid_body_derivative(params: QuadParams) -> None:
    rotor_speed_squared = np.full(
        params.frame.rotor_count,
        hover_rotor_speed_squared_radps2(params),
    )
    state = stationary_state(altitude_m=2.0)
    dynamics = RigidBodyDynamics()
    aggregate = dynamics.aggregate_wrench(
        rotor_forces=rotor_forces(rotor_speed_squared, params),
        rotor_positions_body_m=rotor_positions_body_m(params),
        environment=NoDisturbance().forces(state=state, time_s=0.0),
    )

    assert aggregate.total_thrust_N == pytest.approx(hover_collective_thrust_N(params))
    np.testing.assert_allclose(
        dynamics.state_derivative(state=state, params=params, wrench=aggregate).as_vector(),
        np.zeros(13),
        rtol=0.0,
        atol=1e-12,
    )


def test_environment_force_and_torque_are_delegated_to_core_dynamics(
    params: QuadParams,
) -> None:
    state = QuadState(
        position_world_m=np.array([1.0, 2.0, 3.0]),
        velocity_world_mps=np.array([0.1, -0.2, 0.3]),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.array([0.2, -0.1, 0.4]),
    )
    rotor_speed_squared = np.array([190000.0, 210000.0, 230000.0, 250000.0])
    environment = EnvironmentForces(
        force_world_N=np.array([0.5, -0.25, 0.75]),
        torque_body_Nm=np.array([0.01, -0.02, 0.03]),
    )
    dynamics = RigidBodyDynamics()
    aggregate = dynamics.aggregate_wrench(
        rotor_forces=rotor_forces(rotor_speed_squared, params),
        rotor_positions_body_m=rotor_positions_body_m(params),
        environment=environment,
    )

    actual = dynamics.state_derivative(state=state, params=params, wrench=aggregate)
    expected = state_derivative(
        state=state,
        params=params,
        total_thrust_N=aggregate.total_thrust_N,
        torque_body_Nm=aggregate.torque_body_Nm,
        force_dist_world_N=environment.force_world_N,
        torque_dist_body_Nm=environment.torque_body_Nm,
    )
    np.testing.assert_array_equal(actual.as_vector(), expected.as_vector())

