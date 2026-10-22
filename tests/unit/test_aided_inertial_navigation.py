"""Independent Jacobians, sensor-only initialization and rejected consumer inputs."""

import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from core.contracts import ControllerObservation, ObservationSource, ObservationValidity
from core.contracts.measurement import ImuMeasurement
from core.contracts.navigation_measurement import HeadingFix, NavigationMeasurements, PositionFix
from core.state import (
    QuadState,
    quaternion_conjugate,
    quaternion_from_euler_zyx,
    quaternion_multiply,
    rotation_from_quaternion,
)
from estimation.navigation import AidedInertialEstimator, NavigationEstimateRejected
from estimation.navigation.filter import heading_jacobian, propagate, rotation_increment, wrap
from estimation.navigation.gate import EstimatedNavigationGate
from simulation.clock import SimulationClock

ROOT = Path(__file__).resolve().parents[2]
CONFIG = json.loads((ROOT / "configs/autonomy/phase3_estimated_navigation.json").read_text())[
    "estimator"
]
GRAVITY = 9.80665


def packet(t, position=None, heading=None, force=None):
    imu = ImuMeasurement(t, np.zeros(3), np.array([0.0, 0.0, GRAVITY]) if force is None else force)
    return NavigationMeasurements(
        imu,
        PositionFix(t, np.array(position)) if position is not None else None,
        HeadingFix(t, heading) if heading is not None else None,
        integrated_dt_s=0.005 if t > 0 else 0.0,
        delta_velocity_body_mps=imu.specific_force_body_mps2 * 0.005 if t > 0 else None,
        delta_angle_body_rad=np.zeros(3) if t > 0 else None,
    )


def initialized():
    estimator = AidedInertialEstimator(CONFIG)
    estimator.initialize(packet(0.0, [2.0, -1.0, 1.0], 0.4), stationary_prior=True)
    return estimator


def test_stationary_sensor_alignment_uses_measured_gravity_heading_and_position():
    q = quaternion_from_euler_zyx(0.2, -0.1, 0.4)
    force = rotation_from_quaternion(q).T @ np.array([0.0, 0.0, GRAVITY])
    estimator = AidedInertialEstimator(CONFIG)
    observation = estimator.initialize(
        packet(0.0, [2.0, -1.0, 1.0], 0.4, force), stationary_prior=True
    )
    assert abs(np.dot(observation.attitude, q)) == pytest.approx(1.0)
    assert np.array_equal(observation.state.position_world_m, [2.0, -1.0, 1.0])
    assert np.array_equal(observation.state.velocity_world_mps, [0.0, 0.0, 0.0])
    assert (
        observation.source is ObservationSource.ESTIMATED and observation.field_validity.is_complete
    )
    with pytest.raises(NavigationEstimateRejected, match="stationary prior"):
        AidedInertialEstimator(CONFIG).initialize(
            packet(0.0, [0.0, 0.0, 1.0], 0.0), stationary_prior=False
        )


def test_local_error_transition_matches_independent_finite_differences():
    p, v = np.array([1.0, -2.0, 1.0]), np.array([0.1, -0.2, 0.03])
    q = quaternion_from_euler_zyx(0.15, -0.12, 0.2)
    force, omega = np.array([0.3, -0.2, 9.7]), np.array([0.02, -0.03, 0.04])
    nominal = propagate(p, v, q, force, omega, 0.005, GRAVITY)
    numerical = np.zeros((9, 9))
    h = 1e-6
    for index in range(9):
        delta = np.eye(9)[index] * h
        perturbed = propagate(
            p + delta[:3],
            v + delta[3:6],
            quaternion_multiply(q, rotation_increment(delta[6:])),
            force,
            omega,
            0.005,
            GRAVITY,
        )
        relative_q = quaternion_multiply(quaternion_conjugate(nominal[2]), perturbed[2])
        numerical[:, index] = (
            np.r_[perturbed[0] - nominal[0], perturbed[1] - nominal[1], 2 * relative_q[1:]] / h
        )
    assert np.allclose(nominal[3], numerical, atol=3e-8, rtol=0)


def test_heading_jacobian_matches_local_quaternion_perturbations():
    q = quaternion_from_euler_zyx(0.2, -0.3, 0.6)
    yaw, jacobian = heading_jacobian(q)
    for axis in range(3):
        delta = np.eye(3)[axis] * 1e-6
        perturbed_yaw, _ = heading_jacobian(quaternion_multiply(q, rotation_increment(delta)))
        assert wrap(perturbed_yaw - yaw) / 1e-6 == pytest.approx(jacobian[0, axis + 6], abs=5e-7)


def test_static_measurement_sequence_is_stationary_and_covariance_remains_psd():
    estimator = initialized()
    for index in range(1, 201):
        fix = index % 10 == 0
        observation = estimator.update(
            packet(index * 0.005, [2.0, -1.0, 1.0] if fix else None, 0.4 if fix else None)
        )
        assert np.allclose(observation.state.position_world_m, [2.0, -1.0, 1.0], atol=1e-12)
        assert np.linalg.norm(observation.state.velocity_world_mps) < 1e-12
        assert estimator.minimum_eigenvalue >= 0


@pytest.mark.parametrize("time_s", [0.0, -0.005, 0.02])
def test_nonmonotone_or_missing_imu_requires_explicit_reset(time_s):
    estimator = initialized()
    if time_s < 0:
        with pytest.raises(ValueError):
            packet(time_s)
        return
    with pytest.raises(NavigationEstimateRejected, match="IMU timestamp"):
        estimator.update(packet(time_s))
    with pytest.raises(NavigationEstimateRejected, match="READY"):
        estimator.update(packet(0.005))
    estimator.reset()
    assert estimator.initialize(packet(0.0, [0.0, 0.0, 1.0], 0.0), stationary_prior=True).validity


def test_wrong_aiding_source_outlier_and_dropout_are_rejected():
    for bad in (
        NavigationMeasurements(packet(0.005).imu, PositionFix(0.005, np.zeros(3), "TRUTH")),
        packet(0.005, [3.0, -1.0, 1.0], 0.4),
    ):
        with pytest.raises(NavigationEstimateRejected):
            initialized().update(bad)
    estimator = initialized()
    for index in range(1, 31):
        estimator.update(packet(index * 0.005))
    with pytest.raises(NavigationEstimateRejected, match="aiding is stale"):
        estimator.update(packet(0.155))


@pytest.mark.parametrize("fault", ["source", "fields", "age", "sample_index"])
def test_consumer_rejects_source_validity_age_or_index_without_an_alternative(fault):
    clock = SimulationClock(
        dt_physics_s=0.001, dt_control_s=0.01, dt_sensor_s=0.005, duration_s=1.0
    )
    for _ in range(20):
        clock.advance()
    step = clock.current_step()
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.zeros(3),
    )
    observation = ControllerObservation(
        state, 0.02, True, ObservationSource.ESTIMATED, sample_index=20
    )
    if fault == "source":
        observation = replace(observation, source=ObservationSource.IDEAL_BENCHMARK)
    elif fault == "fields":
        observation = replace(
            observation, validity=False, field_validity=ObservationValidity.all_invalid()
        )
    elif fault == "age":
        observation = replace(observation, timestamp=0.0)
    else:
        observation = replace(observation, sample_index=19)
    gate = EstimatedNavigationGate(0.01)
    with pytest.raises(NavigationEstimateRejected):
        gate.accept(observation, step)
    assert gate.accepted_count == 0 and not gate.accepted_sources


def test_position_fix_cannot_be_mutated_through_an_external_buffer():
    vector = np.array([1.0, 2.0, 3.0])
    fix = PositionFix(0.0, vector)
    vector[:] = 99.0
    assert np.array_equal(fix.position_enu_m, [1.0, 2.0, 3.0])
    with pytest.raises(ValueError):
        fix.position_enu_m.setflags(write=True)
    with pytest.raises(ValueError, match="finite"):
        PositionFix(0.0, np.array([np.nan, 0.0, 0.0]))


def test_integrated_imu_window_must_match_elapsed_sensor_time():
    estimator = initialized()
    with pytest.raises(NavigationEstimateRejected, match="integration window"):
        estimator.update(replace(packet(0.005), integrated_dt_s=0.004))
