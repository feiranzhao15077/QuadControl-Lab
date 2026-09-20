"""Unit contracts for the formal simulation IMU layer."""

from __future__ import annotations

import numpy as np
import pytest

from core.state import QuadState, stationary_state
from simulation.sensors import IdealImu, ImuMeasurement, SensorModelProtocol

pytestmark = pytest.mark.unit


def _state(*, angular_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> QuadState:
    return QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.array(angular_velocity),
    )


def test_ideal_imu_satisfies_sensor_model_protocol() -> None:
    assert isinstance(IdealImu(), SensorModelProtocol)


def test_measurement_owns_immutable_copies() -> None:
    gyro = np.array([1.0, 2.0, 3.0])
    specific_force = np.array([4.0, 5.0, 6.0])
    measurement = ImuMeasurement(
        time_s=0.25,
        angular_velocity_body_radps=gyro,
        specific_force_body_mps2=specific_force,
    )

    gyro[:] = -1.0
    specific_force[:] = -1.0

    np.testing.assert_array_equal(measurement.angular_velocity_body_radps, [1.0, 2.0, 3.0])
    np.testing.assert_array_equal(measurement.specific_force_body_mps2, [4.0, 5.0, 6.0])
    with pytest.raises(ValueError):
        measurement.angular_velocity_body_radps[0] = 0.0


def test_zero_error_terms_are_exactly_transparent() -> None:
    state = _state(angular_velocity=(0.1, -0.2, 0.3))
    acceleration_world = np.array([1.0, 2.0, 3.0])
    measurement = IdealImu(gravity_mps2=9.80665).sample(
        state=state,
        time_s=1.5,
        acceleration_world_mps2=acceleration_world,
    )

    np.testing.assert_array_equal(
        measurement.angular_velocity_body_radps,
        state.angular_velocity_body_radps,
    )
    np.testing.assert_array_equal(
        measurement.specific_force_body_mps2,
        np.array([1.0, 2.0, 12.80665]),
    )
    assert measurement.time_s == 1.5


def test_same_seed_and_call_order_reproduce_noise_sequence() -> None:
    state = stationary_state()

    def sequence(seed: int) -> list[tuple[np.ndarray, np.ndarray]]:
        imu = IdealImu(
            gyro_noise_std_radps=0.02,
            accel_noise_std_mps2=0.04,
            random_seed=seed,
        )
        return [
            (
                sample.angular_velocity_body_radps,
                sample.specific_force_body_mps2,
            )
            for index in range(4)
            for sample in (imu.sample(state=state, time_s=index * 0.01),)
        ]

    first = sequence(17)
    second = sequence(17)
    different = sequence(18)

    for lhs, rhs in zip(first, second, strict=True):
        np.testing.assert_array_equal(lhs[0], rhs[0])
        np.testing.assert_array_equal(lhs[1], rhs[1])
    assert any(
        not np.array_equal(lhs[0], rhs[0])
        for lhs, rhs in zip(first, different, strict=True)
    )


def test_zero_accelerometer_noise_does_not_consume_random_draws() -> None:
    seed = 23
    gyro_std = 0.1
    imu = IdealImu(
        gyro_noise_std_radps=gyro_std,
        accel_noise_std_mps2=0.0,
        random_seed=seed,
    )
    state = stationary_state()
    measured = [imu.sample(state=state, time_s=float(index)) for index in range(3)]

    expected_rng = np.random.default_rng(seed)
    expected = [expected_rng.normal(0.0, gyro_std, size=3) for _ in range(3)]
    for sample, expected_gyro in zip(measured, expected, strict=True):
        np.testing.assert_array_equal(sample.angular_velocity_body_radps, expected_gyro)


def test_bias_random_walk_is_explicit_and_reproducible() -> None:
    seed = 31
    sigma = 0.2
    dt_s = 0.04
    imu = IdealImu(bias_random_walk=sigma, random_seed=seed)

    imu.advance_bias(dt_s=dt_s)

    expected_rng = np.random.default_rng(seed)
    expected = expected_rng.normal(0.0, sigma * np.sqrt(dt_s), size=3)
    np.testing.assert_array_equal(imu.gyro_bias_radps, expected)


def test_reset_clears_bias_without_rewinding_random_sequence() -> None:
    imu = IdealImu(bias_random_walk=0.1, random_seed=7)
    imu.advance_bias(dt_s=0.01)
    first_bias = imu.gyro_bias_radps
    imu.reset()
    np.testing.assert_array_equal(imu.gyro_bias_radps, np.zeros(3))

    imu.advance_bias(dt_s=0.01)
    assert not np.array_equal(imu.gyro_bias_radps, first_bias)


def test_sampling_does_not_modify_truth_or_acceleration_input() -> None:
    state = _state(angular_velocity=(0.1, 0.2, 0.3))
    state_before = state.as_vector()
    acceleration = np.array([1.0, -2.0, 3.0])
    acceleration_before = acceleration.copy()

    IdealImu().sample(
        state=state,
        time_s=0.0,
        acceleration_world_mps2=acceleration,
    )

    np.testing.assert_array_equal(state.as_vector(), state_before)
    np.testing.assert_array_equal(acceleration, acceleration_before)
