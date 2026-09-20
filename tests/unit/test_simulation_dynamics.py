"""Unit contracts for simulation-layer force and moment aggregation."""

from __future__ import annotations

import numpy as np
import pytest

from core.motor import RotorForces
from simulation.dynamics import AggregatedWrench, DynamicsProtocol, RigidBodyDynamics
from simulation.environment import EnvironmentForces

pytestmark = pytest.mark.unit


def _rotor_forces(*, thrust: np.ndarray, yaw_torque: np.ndarray) -> RotorForces:
    count = thrust.size
    return RotorForces(
        thrust_N=thrust,
        drag_torque_Nm=np.abs(yaw_torque),
        yaw_torque_body_Nm=yaw_torque,
        total_thrust_N=float(np.sum(thrust)),
        total_yaw_torque_body_Nm=float(np.sum(yaw_torque)),
        above_omega_max=np.zeros(count, dtype=bool),
        below_omega_min=np.zeros(count, dtype=bool),
    )


def _environment(
    *, force_world: np.ndarray | None = None, torque_body: np.ndarray | None = None
) -> EnvironmentForces:
    return EnvironmentForces(
        force_world_N=np.zeros(3) if force_world is None else force_world,
        torque_body_Nm=np.zeros(3) if torque_body is None else torque_body,
    )


def test_rigid_body_dynamics_satisfies_protocol() -> None:
    assert isinstance(RigidBodyDynamics(), DynamicsProtocol)


def test_aggregated_wrench_owns_immutable_copies() -> None:
    torque = np.array([1.0, 2.0, 3.0])
    force_dist = np.array([4.0, 5.0, 6.0])
    torque_dist = np.array([7.0, 8.0, 9.0])
    wrench = AggregatedWrench(
        total_thrust_N=10.0,
        torque_body_Nm=torque,
        force_dist_world_N=force_dist,
        torque_dist_body_Nm=torque_dist,
        from_rotors=True,
    )

    torque[:] = 0.0
    force_dist[:] = 0.0
    torque_dist[:] = 0.0

    np.testing.assert_array_equal(wrench.torque_body_Nm, [1.0, 2.0, 3.0])
    np.testing.assert_array_equal(wrench.force_dist_world_N, [4.0, 5.0, 6.0])
    np.testing.assert_array_equal(wrench.torque_dist_body_Nm, [7.0, 8.0, 9.0])
    with pytest.raises(ValueError):
        wrench.torque_body_Nm[0] = 0.0


def test_symmetric_rotor_forces_cancel_all_body_torques() -> None:
    positions = np.array(
        [[1.0, -1.0, 0.0], [1.0, 1.0, 0.0], [-1.0, 1.0, 0.0], [-1.0, -1.0, 0.0]]
    )
    forces = _rotor_forces(
        thrust=np.full(4, 2.0),
        yaw_torque=np.array([0.1, -0.1, 0.1, -0.1]),
    )

    wrench = RigidBodyDynamics().aggregate_wrench(
        rotor_forces=forces,
        rotor_positions_body_m=positions,
        environment=_environment(),
    )

    assert wrench.total_thrust_N == 8.0
    np.testing.assert_array_equal(wrench.torque_body_Nm, np.zeros(3))
    assert wrench.from_rotors


def test_single_rotor_moment_uses_body_flu_cross_product_and_motor_yaw_sign() -> None:
    forces = _rotor_forces(thrust=np.array([3.0]), yaw_torque=np.array([-0.2]))
    wrench = RigidBodyDynamics().aggregate_wrench(
        rotor_forces=forces,
        rotor_positions_body_m=np.array([[2.0, -4.0, 0.5]]),
        environment=_environment(),
    )

    np.testing.assert_array_equal(wrench.torque_body_Nm, [-12.0, -6.0, -0.2])


def test_environment_terms_remain_in_their_disturbance_channels() -> None:
    force_dist = np.array([1.0, -2.0, 3.0])
    torque_dist = np.array([0.1, 0.2, -0.3])
    wrench = RigidBodyDynamics().aggregate_wrench(
        rotor_forces=_rotor_forces(thrust=np.ones(2), yaw_torque=np.zeros(2)),
        rotor_positions_body_m=np.array([[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]]),
        environment=_environment(force_world=force_dist, torque_body=torque_dist),
    )

    np.testing.assert_array_equal(wrench.force_dist_world_N, force_dist)
    np.testing.assert_array_equal(wrench.torque_dist_body_Nm, torque_dist)
    np.testing.assert_array_equal(wrench.torque_body_Nm, np.zeros(3))


@pytest.mark.parametrize(
    "positions",
    [np.zeros((3, 3)), np.zeros((4, 2)), np.full((4, 3), np.nan)],
)
def test_aggregation_rejects_invalid_rotor_positions(positions: np.ndarray) -> None:
    forces = _rotor_forces(thrust=np.ones(4), yaw_torque=np.zeros(4))
    with pytest.raises(ValueError, match="rotor_positions_body_m"):
        RigidBodyDynamics().aggregate_wrench(
            rotor_forces=forces,
            rotor_positions_body_m=positions,
            environment=_environment(),
        )


def test_aggregation_rejects_mismatched_rotor_force_channels() -> None:
    forces = _rotor_forces(thrust=np.ones(4), yaw_torque=np.zeros(3))
    with pytest.raises(ValueError, match="rotor force count mismatch"):
        RigidBodyDynamics().aggregate_wrench(
            rotor_forces=forces,
            rotor_positions_body_m=np.zeros((4, 3)),
            environment=_environment(),
        )


@pytest.mark.parametrize("total_thrust", [-1.0, np.nan, np.inf])
def test_aggregated_wrench_rejects_invalid_total_thrust(total_thrust: float) -> None:
    with pytest.raises(ValueError, match="total_thrust_N"):
        AggregatedWrench(
            total_thrust_N=total_thrust,
            torque_body_Nm=np.zeros(3),
            force_dist_world_N=np.zeros(3),
            torque_dist_body_Nm=np.zeros(3),
            from_rotors=True,
        )

