"""Generator checks use neutral parameters, never candidate fits on held-out inputs."""

import copy

import numpy as np
import pytest

from core.state import quaternion_from_euler_zyx, rotation_from_quaternion
from tools.accept_heading_shadow_holdout import classify_fit, transform_window
from tools.heading_shadow_holdout_inputs import MotionPackets, kinematics, packet_from_row
from tools.heading_shadow_stress_support import packet_values


def neutral():
    return {
        "position_offset": [1.0, -2.0, 3.0],
        "velocity": [0.1, 0.2, -0.1],
        "position_terms": [[0, 0.7, 0.23, 0.1], [1, 0.4, 0.41, -0.2], [2, 0.2, 0.31, 0.5]],
        "euler_offset": [0.1, -0.2, 0.3],
        "euler_rates": [0.0, 0.0, 0.02],
        "euler_terms": [[0, 0.05, 0.37, 0.2], [1, 0.07, 0.27, -0.1], [2, 0.1, 0.19, 0.4]],
    }


def noise():
    return {
        "gravity_mps2": 9.80665,
        "accel_density": 0.001,
        "gyro_density": 0.00005,
        "position_std_m": 0.005,
        "sample_period_s": 0.05,
    }


@pytest.mark.parametrize("t", [0.0, 0.7, 2.3])
def test_closed_form_motion_derivatives_and_body_angular_rate(t):
    motion = neutral()
    epsilon = 1e-5
    p, v, a, euler, r, omega = kinematics(t, motion)
    plus = kinematics(t + epsilon, motion)
    minus = kinematics(t - epsilon, motion)
    np.testing.assert_allclose((plus[0] - minus[0]) / (2 * epsilon), v, atol=1e-9)
    np.testing.assert_allclose((plus[1] - minus[1]) / (2 * epsilon), a, atol=1e-9)
    skew = r.T @ (plus[4] - minus[4]) / (2 * epsilon)
    np.testing.assert_allclose([skew[2, 1], skew[0, 2], skew[1, 0]], omega, atol=1e-9)
    np.testing.assert_allclose(
        r, rotation_from_quaternion(quaternion_from_euler_zyx(*euler)), atol=1e-12
    )
    np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-12)
    assert np.linalg.det(r) == pytest.approx(1.0) and p.shape == (3,)


def test_midpoint_specific_force_and_endpoint_aids_with_zero_noise():
    calibration = noise()
    calibration.update(accel_density=0.0, gyro_density=0.0, position_std_m=0.0)
    config = {
        "seed": 7,
        "motion": neutral(),
        "imu_period_s": 0.005,
        "primary_bias_rad": 0.0,
        "primary_white_std_rad": 0.0,
    }
    source = MotionPackets(config, calibration, "primary")
    first = source.next()
    assert first.integrated_dt_s == 0.0 and first.delta_angle_body_rad is None
    for index in range(1, 11):
        packet = source.next()
        mid = kinematics(index * 0.005 - 0.0025, config["motion"])
        np.testing.assert_allclose(
            mid[4] @ packet.imu.specific_force_body_mps2 - [0.0, 0.0, 9.80665], mid[2], atol=1e-12
        )
        np.testing.assert_allclose(packet.delta_angle_body_rad, mid[5] * 0.005, atol=1e-12)
    np.testing.assert_allclose(
        packet.position.position_enu_m, kinematics(0.05, config["motion"])[0], atol=1e-12
    )


def test_seed_reproducibility_codec_and_aid_rng_cannot_change_imu_draws():
    cfg = {
        "seed": 7,
        "motion": neutral(),
        "imu_period_s": 0.005,
        "primary_bias_rad": 0.002,
        "primary_white_std_rad": 0.001,
    }
    altered = copy.deepcopy(noise())
    altered["sample_period_s"] = 0.1
    a, b, c = (
        MotionPackets(cfg, noise(), "primary"),
        MotionPackets(cfg, noise(), "primary"),
        MotionPackets(cfg, altered, "primary"),
    )
    for _ in range(101):
        p, q, other = a.next(), b.next(), c.next()
        values = packet_values(p)
        assert values.tobytes() == packet_values(q).tobytes()
        assert values.tobytes() == packet_values(packet_from_row(values, "primary")).tobytes()
        np.testing.assert_array_equal(
            p.imu.specific_force_body_mps2, other.imu.specific_force_body_mps2
        )
        np.testing.assert_array_equal(
            p.imu.angular_velocity_body_radps, other.imu.angular_velocity_body_radps
        )


def packed_fixture():
    cfg = {
        "seed": 7,
        "motion": neutral(),
        "imu_period_s": 0.005,
        "primary_bias_rad": 0.002,
        "primary_white_std_rad": 0.001,
    }
    source = MotionPackets(cfg, noise(), "primary")
    data = np.asarray([packet_values(source.next())[3:] for _ in range(41)])
    return (
        data,
        np.array([[0.0, 0.3], [0.2, 0.31]]),
        {"shadow": {"monitor": {"calibration": noise()}}},
    )


def test_paired_common_drift_preserves_relative_difference_without_mutating_input():
    data, refs, spec = packed_fixture()
    original = data.tobytes(), refs.tobytes()
    changed, other = transform_window(
        data, refs, {"id": "COMMON_DRIFT", "rate_radps": 0.00025}, spec
    )
    assert (data.tobytes(), refs.tobytes()) == original
    assert not np.shares_memory(data, changed) and not np.shares_memory(refs, other)
    assert changed[-1, 14] - other[-1, 1] == pytest.approx(data[-1, 14] - refs[-1, 1], abs=1e-12)


def test_gyro_fault_is_interval_bias_and_does_not_change_position_or_heading():
    data, refs, spec = packed_fixture()
    beta = np.array([0.001, -0.002, 0.003])
    changed, _ = transform_window(
        data, refs, {"id": "GYRO_BIAS", "beta_radps": beta.tolist()}, spec
    )
    np.testing.assert_array_equal(changed[:, 11:16], data[:, 11:16])
    np.testing.assert_allclose(
        changed[1:, 7:10] - data[1:, 7:10], np.tile(beta * 0.005, (40, 1)), atol=1e-15
    )
    np.testing.assert_array_equal(changed[0], data[0])


def test_acceptance_distinguishes_usable_nominal_and_required_weak_refusal():
    nominal = {"expected_statuses": ["NO_DRIFT_EVIDENCE_IN_THIS_RECORD"]}
    assert classify_fit({"status": "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"}, nominal, False)
    assert not classify_fit({"status": "UNAVAILABLE_SENSOR_INITIALIZATION"}, nominal, False)
    assert classify_fit({"status": "UNAVAILABLE_SENSOR_INITIALIZATION"}, nominal, True)
    assert not classify_fit({"status": "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"}, nominal, True)
