"""Dense/Markov equivalence and full-rate gauge/fail-closed validation."""

import json
from dataclasses import replace

import numpy as np
import pytest

from core.state import quaternion_from_euler_zyx
from navigation.heading_observability import _linear_system, _preintegrate, identify
from navigation.heading_observability_fullrate import (
    identify_fullrate,
    preintegrate_blocks,
    whiten_system,
)
from tools.study_heading_observability import SPEC, analytic_fixture


@pytest.fixture
def spec():
    return json.loads(SPEC.read_text())


@pytest.mark.parametrize("period", [1.0, 0.05])
def test_dense_markov_whitening_equivalence(spec, period):
    spec["calibration"]["sample_period_s"] = period
    samples = analytic_fixture(spec, amplitude=2.0, seed=1)
    selected, covariance = _preintegrate(samples, 4.0, spec["calibration"])
    q0 = quaternion_from_euler_zyx(0.001, -0.002, 0.31)
    a, y, _ = _linear_system(selected, covariance, q0, spec["calibration"])
    blocks = preintegrate_blocks(samples, 4.0, spec["calibration"])
    other_a, other_y = whiten_system(blocks, q0, spec["calibration"])
    np.testing.assert_allclose(other_a, a, rtol=1e-9, atol=2e-8)
    np.testing.assert_allclose(other_y, y, rtol=1e-9, atol=2e-8)


def test_complete_dense_markov_result_equivalence(spec):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1)
    a = identify(samples, spec["calibration"], duration_s=20.0)
    b = identify_fullrate(samples, spec["calibration"], duration_s=20.0)
    assert a["status"] == b["status"]
    for key in ("bias_rad", "local_std_rad", "information_rad_minus2"):
        np.testing.assert_allclose(a[key], b[key], rtol=1e-8, atol=1e-10)


@pytest.mark.parametrize("mode", ["static", "vertical", "yaw"])
def test_fullrate_gauge(spec, mode):
    spec["calibration"]["sample_period_s"] = 0.05
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False, mode=mode)
    assert (
        identify_fullrate(samples, spec["calibration"], duration_s=4.0)["status"] == "UNOBSERVABLE"
    )


def test_fullrate_missing_aid_and_nonfinite_imu_rejected(spec):
    spec["calibration"]["sample_period_s"] = 0.05
    samples = list(analytic_fixture(spec, amplitude=2.0, seed=1))
    samples[10] = replace(samples[10], heading=None)
    with pytest.raises(ValueError, match="aid missing"):
        identify_fullrate(samples, spec["calibration"], duration_s=4.0)
    samples[10] = replace(samples[10], heading=0.3, delta_angle=(float("nan"), 0.0, 0.0))
    with pytest.raises(ValueError, match="Nonfinite"):
        identify_fullrate(samples, spec["calibration"], duration_s=4.0)
