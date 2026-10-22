"""Numerical input Jacobian, white-noise Monte Carlo and unchanged rejection gates."""

import json
from dataclasses import replace

import numpy as np
import pytest

from core.contracts.navigation_measurement import PositionFix
from core.state import quaternion_conjugate, quaternion_from_euler_zyx, quaternion_multiply
from estimation.navigation import AidedInertialEstimator, NavigationEstimateRejected
from estimation.navigation.filter import propagate
from estimation.navigation.noise_covariance import interval_covariance, right_jacobian
from navigation.covariance_matching import matched_estimator
from navigation.forest import ROOT
from tests.unit.test_aided_inertial_navigation import packet

BASE = json.loads((ROOT / "configs/autonomy/phase3_estimated_navigation.json").read_text())[
    "estimator"
]
PROFILES = json.loads((ROOT / "configs/autonomy/sensor_noise_v1.json").read_text())["profiles"]


def test_interval_covariance_matches_independent_input_finite_difference():
    q = quaternion_from_euler_zyx(0.31, -0.24, 0.55)
    force, omega = np.array([0.8, -0.2, 9.6]), np.array([0.2, -0.3, 0.4])
    dt, na, ng = 0.01, 0.002, 0.0001
    args = (np.zeros(3), np.zeros(3), q, force, omega, dt, 9.80665)
    nominal = propagate(*args)
    influence = np.zeros((9, 6))
    for i in range(6):
        d = np.eye(6)[i] * 1e-5
        r = propagate(np.zeros(3), np.zeros(3), q, force + d[:3], omega + d[3:], dt, 9.80665)
        local = quaternion_multiply(quaternion_conjugate(nominal[2]), r[2])
        influence[:, i] = np.r_[r[0] - nominal[0], r[1] - nominal[1], 2 * local[1:]] / 1e-5
    expected = (influence * np.array([na**2 / dt] * 3 + [ng**2 / dt] * 3)) @ influence.T
    actual = interval_covariance(q, force, omega, dt, na, ng)
    np.testing.assert_allclose(actual, expected, rtol=3e-4, atol=2e-16)
    assert np.linalg.eigvalsh(actual).min() > -1e-20


def test_constant_interval_acceleration_has_quarter_not_third_position_variance():
    dt, density = 0.005, 0.002
    q = interval_covariance(
        np.array([1.0, 0, 0, 0]), np.array([0.0, 0, 9.80665]), np.zeros(3), dt, density, 0
    )
    np.testing.assert_allclose(np.diag(q)[:3], density**2 * dt**3 / 4)
    np.testing.assert_allclose(q[:3, 3:6], np.eye(3) * density**2 * dt**2 / 2)
    assert np.array_equal(right_jacobian(np.zeros(3)), np.eye(3))


def test_monte_carlo_input_noise_reproduces_process_covariance():
    rng = np.random.default_rng(20261022001)
    q = quaternion_from_euler_zyx(0.12, -0.08, 0.2)
    f, w = np.array([0.2, 0.1, 9.7]), np.array([0.1, -0.2, 0.05])
    dt, na, ng = 0.01, 0.02, 0.002
    nominal = propagate(np.zeros(3), np.zeros(3), q, f, w, dt, 9.80665)
    samples = []
    for e in rng.standard_normal((5000, 6)) * np.array(
        [na / np.sqrt(dt)] * 3 + [ng / np.sqrt(dt)] * 3
    ):
        r = propagate(np.zeros(3), np.zeros(3), q, f + e[:3], w + e[3:], dt, 9.80665)
        local = quaternion_multiply(quaternion_conjugate(nominal[2]), r[2])
        samples.append(np.r_[r[0] - nominal[0], r[1] - nominal[1], 2 * local[1:]])
    empirical = np.cov(np.array(samples), rowvar=False)
    expected = interval_covariance(q, f, w, dt, na, ng)
    assert np.linalg.norm(empirical - expected) / np.linalg.norm(expected) < 0.06


def test_matching_is_declaration_based_and_preserves_every_gate():
    for name in ["low", "medium", "high", "gps_scale"]:
        noise = PROFILES[name]
        matched = matched_estimator(BASE, noise)
        assert (
            matched["position_fix_std_m"]
            == matched["initial_position_std_m"]
            == noise["position_std_m"]
        )
        assert matched["accel_noise_density_mps2_sqrt_hz"] == noise["accel_density"]
        assert matched["gyro_noise_density_radps_sqrt_hz"] == noise["gyro_density"]
        for key in BASE:
            if key not in {
                "position_fix_std_m",
                "initial_position_std_m",
                "accel_noise_density_mps2_sqrt_hz",
                "gyro_noise_density_radps_sqrt_hz",
                "initial_velocity_std_mps",
                "initial_attitude_std_rad",
            }:
                assert matched[key] == BASE[key]
        assert matched["initial_velocity_std_mps"] == 0
    assert matched_estimator(BASE, PROFILES["zero"]) == BASE


@pytest.mark.parametrize("profile", ["low", "medium", "high", "gps_scale"])
def test_actual_outlier_and_stale_data_still_invalidate_estimator(profile):
    cfg = matched_estimator(BASE, PROFILES[profile])
    e = AidedInertialEstimator(cfg)
    e.initialize(packet(0.0, [0.0, 0.0, 0.0], 0.0), stationary_prior=True)
    jump = 20 * cfg["position_fix_std_m"] + 1
    with pytest.raises(NavigationEstimateRejected, match="innovation"):
        e.update(packet(0.005, [jump, 0, 0], 0.0))
    assert e.innovation_records["position"]["nis"] > BASE["position_nis_limit"]
    with pytest.raises(NavigationEstimateRejected, match="READY"):
        e.update(packet(0.01, [0.0, 0.0, 0.0], 0.0))
    e = AidedInertialEstimator(cfg)
    e.initialize(packet(0.0, [0.0, 0.0, 0.0], 0.0), stationary_prior=True)
    stale = replace(packet(0.005), position=PositionFix(0.0, np.zeros(3)))
    with pytest.raises(NavigationEstimateRejected, match="stale"):
        e.update(stale)


def test_unknown_covariance_model_and_invalid_density_are_rejected():
    with pytest.raises(ValueError):
        AidedInertialEstimator({**BASE, "process_covariance_model": "UNKNOWN"})
    with pytest.raises(ValueError):
        matched_estimator(BASE, {**PROFILES["high"], "accel_density": float("nan")})
