"""Gauge, local recovery, correlated uncertainty and sensor boundary checks."""

import json
from dataclasses import fields, replace

import numpy as np
import pytest

from core.state import quaternion_from_euler_zyx, quaternion_multiply, rotation_from_quaternion
from estimation.navigation.filter import heading_jacobian, rotation_increment, wrap
from navigation.heading_observability import (
    SensorSample,
    _linear_system,
    _preintegrate,
    identify,
    load_sensors,
)
from tools.study_heading_observability import SPEC, analytic_fixture


@pytest.fixture
def spec():
    return json.loads(SPEC.read_text())


@pytest.mark.parametrize("mode", ["static", "vertical", "yaw"])
def test_yaw_bias_gauge_without_horizontal_acceleration(spec, mode):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False, mode=mode)
    result = identify(samples, spec["calibration"], duration_s=20.0)
    assert result["status"] == "UNOBSERVABLE"
    assert result["bias_rad"] is None


@pytest.mark.parametrize("bias", [-0.003, 0.0, 0.003])
def test_noiseless_excitation_recovers_signed_bias_without_prior(spec, bias):
    spec["fixtures"]["bias_rad"] = bias
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False)
    result = identify(samples, spec["calibration"], duration_s=20.0)
    assert result["information_rad_minus2"] > 0
    assert result["local_std_rad"] > 0
    assert abs(result["bias_rad"] - bias) < 1e-8


def test_heading_world_tangent_jacobian():
    q = quaternion_from_euler_zyx(0.2, -0.1, 0.3)
    yaw, h = heading_jacobian(q)
    expected = h[0, 6:9] @ rotation_from_quaternion(q).T
    for axis in range(3):
        delta = np.eye(3)[axis] * 1e-7
        changed, _ = heading_jacobian(quaternion_multiply(rotation_increment(delta), q))
        assert abs(wrap(changed - yaw) / 1e-7 - expected[axis]) < 1e-7


def test_full_covariance_retains_temporal_and_cross_sensor_terms(spec):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False)
    selected, covariance = _preintegrate(samples, 4.0, spec["calibration"])
    _, _, joint = _linear_system(
        selected, covariance, quaternion_from_euler_zyx(0.0, 0.0, 0.3), spec["calibration"]
    )
    assert np.allclose(joint, joint.T, atol=1e-15)
    assert np.linalg.eigvalsh(joint).min() > 0
    assert np.linalg.norm(joint[4:8, 8:12]) > 0
    assert np.linalg.norm(joint[8:11, 11]) > 0


def test_missing_interval_or_aid_rejected(spec):
    samples = list(analytic_fixture(spec, amplitude=2.0, seed=1, noise=False))
    with pytest.raises(ValueError, match="interval"):
        identify(samples[:20] + samples[21:], spec["calibration"], duration_s=4.0)
    samples[200] = replace(samples[200], position=None)
    with pytest.raises(ValueError, match="aid missing"):
        identify(samples, spec["calibration"], duration_s=4.0)


def test_loader_ignores_all_truth_estimate_and_injection_metadata(tmp_path):
    row = {
        "time_s": 0.0,
        "imu_specific_force": [0.0, 0.0, 9.8],
        "delta_velocity_body_mps": None,
        "delta_angle_body_rad": None,
        "integrated_interval_s": 0.0,
        "heading_fix": 0.3,
    }
    position = {
        "time_s": 0.0,
        "source": "SIMULATED_BACKUP_POSITION_FIX",
        "dropped": False,
        "position_enu_m": [1.0, 2.0, 3.0],
    }
    a, b = tmp_path / "a.jsonl", tmp_path / "b.jsonl"
    a.write_text(json.dumps(row) + "\n")
    b.write_text(json.dumps(position) + "\n")
    original = load_sensors(a, b)
    for key in (
        "truth_state_audit_only",
        "estimate_state",
        "innovation_records",
        "applied_bias_rad",
        "ideal_heading_audit_only_rad",
        "errors_p_v_att_omega",
    ):
        row[key] = "POISONED_NOT_A_NUMBER"
    a.write_text(json.dumps(row) + "\n")
    assert load_sensors(a, b) == original
    assert {f.name for f in fields(SensorSample)} == {
        "time_s",
        "force",
        "delta_velocity",
        "delta_angle",
        "interval_s",
        "position",
        "heading",
    }
