"""Physical conventions of the formal IMU measurement model."""

from __future__ import annotations

import numpy as np
import pytest

from core.state import QuadState, stationary_state
from simulation.sensors import IdealImu

pytestmark = pytest.mark.physics

GRAVITY_MPS2 = 9.80665


def _state(
    *,
    attitude_wb: np.ndarray,
    angular_velocity_body_radps: np.ndarray | None = None,
) -> QuadState:
    return QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=attitude_wb,
        angular_velocity_body_radps=(
            np.zeros(3)
            if angular_velocity_body_radps is None
            else angular_velocity_body_radps
        ),
    )


def test_stationary_level_imu_reads_positive_body_z_specific_force() -> None:
    measurement = IdealImu(gravity_mps2=GRAVITY_MPS2).sample(
        state=stationary_state(),
        time_s=0.0,
    )
    np.testing.assert_allclose(
        measurement.specific_force_body_mps2,
        [0.0, 0.0, GRAVITY_MPS2],
        rtol=0.0,
        atol=1e-15,
    )


def test_free_fall_imu_reads_zero_specific_force() -> None:
    measurement = IdealImu(gravity_mps2=GRAVITY_MPS2).sample(
        state=stationary_state(),
        time_s=0.0,
        acceleration_world_mps2=np.array([0.0, 0.0, -GRAVITY_MPS2]),
    )
    np.testing.assert_allclose(measurement.specific_force_body_mps2, np.zeros(3), atol=1e-15)


def test_world_acceleration_is_reported_as_body_specific_force() -> None:
    acceleration_world = np.array([1.0, -2.0, 3.0])
    measurement = IdealImu(gravity_mps2=GRAVITY_MPS2).sample(
        state=stationary_state(),
        time_s=0.0,
        acceleration_world_mps2=acceleration_world,
    )
    np.testing.assert_allclose(
        measurement.specific_force_body_mps2,
        [1.0, -2.0, 3.0 + GRAVITY_MPS2],
        rtol=0.0,
        atol=1e-15,
    )


def test_attitude_rotates_world_specific_force_into_body_flu() -> None:
    half_sqrt_two = np.sqrt(0.5)
    roll_90_state = _state(
        attitude_wb=np.array([half_sqrt_two, half_sqrt_two, 0.0, 0.0])
    )
    measurement = IdealImu(gravity_mps2=GRAVITY_MPS2).sample(
        state=roll_90_state,
        time_s=0.0,
    )
    np.testing.assert_allclose(
        measurement.specific_force_body_mps2,
        [0.0, GRAVITY_MPS2, 0.0],
        rtol=0.0,
        atol=1e-14,
    )


def test_gyroscope_preserves_body_flu_angular_velocity() -> None:
    omega_body = np.array([0.2, -0.3, 0.4])
    state = _state(
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=omega_body,
    )
    measurement = IdealImu().sample(state=state, time_s=0.0)
    np.testing.assert_array_equal(measurement.angular_velocity_body_radps, omega_body)

