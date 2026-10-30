"""Independent sensitivity, dense covariance and gauge-breaking references."""

import json
from dataclasses import replace

import numpy as np
import pytest

from core.state import rotation_from_quaternion
from navigation.heading_gyro_constraint import (
    identify_gyro,
    linear_rows,
    preintegrate_gyro,
    whiten_rows,
)
from navigation.heading_observability_fullrate import preintegrate_blocks
from tools.study_heading_observability import ROOT, analytic_fixture


@pytest.fixture
def spec():
    return json.loads(
        (ROOT / "configs/autonomy/heading_observability_fullrate_v1.json").read_text()
    )


POLICY = {"decision_sigma": 3.5, "maximum_whitened_residual_rms": 2.0}


def biased(samples, beta):
    return tuple(
        replace(s, delta_angle=tuple(np.asarray(s.delta_angle) + beta * s.interval_s))
        if s.delta_angle is not None
        else s
        for s in samples
    )


@pytest.mark.parametrize("axis", [0, 1, 2])
@pytest.mark.parametrize("mode", ["horizontal", "yaw"])
def test_all_gyro_bias_sensitivities_match_reintegrated_central_difference(spec, axis, mode):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False, mode=mode)
    cfg, epsilon = spec["calibration"], 1e-6
    blocks = preintegrate_gyro(samples, 4.0, cfg)
    # Actual bias is subtracted from raw gyro, so perturbing measured gyro in
    # the opposite direction is the independent finite-difference oracle.
    plus = preintegrate_blocks(biased(samples, -np.eye(3)[axis] * epsilon), 4.0, cfg)
    minus = preintegrate_blocks(biased(samples, np.eye(3)[axis] * epsilon), 4.0, cfg)
    for nominal, a, b in zip(blocks, plus, minus, strict=True):
        expected_p = (a[1] - b[1]) / (2 * epsilon)
        rotation = rotation_from_quaternion(nominal[2])
        derivative = (
            rotation.T
            @ (rotation_from_quaternion(a[2]) - rotation_from_quaternion(b[2]))
            / (2 * epsilon)
        )
        expected_angle = np.array([derivative[2, 1], derivative[0, 2], derivative[1, 0]])
        np.testing.assert_allclose(nominal[5][:3, axis], expected_p, atol=5e-8, rtol=1e-7)
        np.testing.assert_allclose(nominal[5][6:9, axis], expected_angle, atol=1e-8, rtol=1e-7)


def dense_whiten(rows):
    sizes = [len(r[1]) for r in rows]
    offsets = np.cumsum([0, *sizes])
    joint = np.zeros((sum(sizes), sum(sizes)))
    covariance, cross = np.zeros((9, 9)), np.zeros((9, 0))
    for i, (_, _, h, noise, f, process) in enumerate(rows):
        covariance = f @ covariance @ f.T + process
        cross = f @ cross
        target = slice(offsets[i], offsets[i + 1])
        joint[target, target] = h @ covariance @ h.T + noise
        for j in range(i):
            other = slice(offsets[j], offsets[j + 1])
            value = h @ cross[:, 9 * j : 9 * j + 9] @ rows[j][2].T
            joint[target, other], joint[other, target] = value, value.T
        cross = np.column_stack((cross, covariance.copy()))
    rhs = np.vstack([np.column_stack((r[0], r[1])) for r in rows])
    result = np.linalg.solve(np.linalg.cholesky((joint + joint.T) / 2), rhs)
    return result[:, :-1], result[:, -1], joint


def test_reference_whitening_matches_dense_and_preserves_shared_imu_covariance(spec):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False)
    cfg = {**spec["calibration"], "reference_std_rad": 0.001}
    blocks = preintegrate_gyro(samples, 4.0, cfg)
    references = {
        round(b[0].time_s, 9): 0.301
        for b in blocks
        if abs(b[0].time_s * 5 - round(b[0].time_s * 5)) < 1e-8
    }
    rows = linear_rows(blocks, cfg, references)
    a, y = whiten_rows(rows)
    expected_a, expected_y, joint = dense_whiten(rows)
    np.testing.assert_allclose(a, expected_a, atol=2e-8, rtol=1e-9)
    np.testing.assert_allclose(y, expected_y, atol=2e-8, rtol=1e-9)
    # At t=.2 both yaw observations share nonzero IMU error.
    assert joint[20, 21] > 0


@pytest.mark.parametrize("change", [-0.003, 0.0, 0.003])
def test_static_unknown_gyro_gauge_and_stable_reference_recovery(spec, change):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False, mode="static")
    samples = tuple(
        replace(s, heading=s.heading + change * s.time_s / 20) if s.heading is not None else s
        for s in samples
    )
    cfg = {**spec["calibration"], "reference_std_rad": 0.001}
    blocks = preintegrate_gyro(samples, 20.0, cfg)
    assert identify_gyro(blocks, cfg, POLICY)["status"] == "UNOBSERVABLE_DRIFT"
    references = {
        round(b[0].time_s, 9): 0.301
        for b in blocks
        if abs(b[0].time_s * 5 - round(b[0].time_s * 5)) < 1e-8
    }
    result = identify_gyro(blocks, cfg, POLICY, references)
    assert abs(result["end_change_rad"] - change) < 1e-8
    expected = "LOCAL_LINEAR_DRIFT_EVIDENCE" if change else "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
    assert result["status"] == expected
    assert (
        identify_gyro(blocks, cfg, POLICY, references, free_reference_drift=True)["status"]
        == "UNOBSERVABLE_DRIFT"
    )


def test_gyro_only_does_not_become_primary_heading_drift_with_reference(spec):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False, mode="static")
    beta = np.array([0.0, 0.0, 0.0001])
    cfg = {**spec["calibration"], "reference_std_rad": 0.001}
    blocks = preintegrate_gyro(biased(samples, beta), 20.0, cfg)
    references = {
        round(b[0].time_s, 9): 0.301
        for b in blocks
        if abs(b[0].time_s * 5 - round(b[0].time_s * 5)) < 1e-8
    }
    result = identify_gyro(blocks, cfg, POLICY, references)
    assert result["status"] == "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
    assert abs(result["end_change_rad"]) < 1e-8
    np.testing.assert_allclose(result["estimated_gyro_bias_radps"], beta, atol=1e-9)


@pytest.mark.parametrize("malformed", ["std", "nonfinite", "timestamp", "missing"])
def test_malformed_reference_refused(spec, malformed):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False)
    cfg = {**spec["calibration"], "reference_std_rad": 0.001}
    blocks = preintegrate_gyro(samples, 4.0, cfg)
    references = {round(b[0].time_s, 9): 0.3 for b in blocks}
    if malformed == "std":
        cfg["reference_std_rad"] = 0.0
    elif malformed == "nonfinite":
        references[0.0] = float("nan")
    elif malformed == "timestamp":
        references[0.025] = 0.3
    else:
        references = {}
    with pytest.raises(ValueError):
        linear_rows(blocks, cfg, references, free_reference_drift=malformed == "missing")


def test_initial_interval_refused(spec):
    samples = list(analytic_fixture(spec, amplitude=2.0, seed=1, noise=False))
    samples[0] = replace(
        samples[0], interval_s=0.005, delta_angle=(0.0, 0.0, 0.0), delta_velocity=(0.0, 0.0, 0.0)
    )
    with pytest.raises(ValueError, match="First"):
        preintegrate_gyro(samples, 4.0, spec["calibration"])
