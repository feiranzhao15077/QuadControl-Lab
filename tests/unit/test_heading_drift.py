"""Dense covariance equivalence, independent drift/offset gauges and refusal."""

import json
from dataclasses import replace

import numpy as np
import pytest

from core.state import quaternion_from_euler_zyx
from navigation.heading_drift import identify_drift, marginal_information
from navigation.heading_observability import _linear_system, _preintegrate
from navigation.heading_observability_fullrate import preintegrate_blocks, whiten_system
from tests.unit.test_heading_bias_application import application
from tools.study_heading_drift import load_metadata, shadow_replay
from tools.study_heading_observability import ROOT, analytic_fixture


@pytest.fixture
def spec():
    return json.loads(
        (ROOT / "configs/autonomy/heading_observability_fullrate_v1.json").read_text()
    )


POLICY = {"decision_sigma": 3.5, "maximum_whitened_residual_rms": 2.0}


def add_drift(samples, change, duration):
    return tuple(
        replace(r, heading=r.heading + change * r.time_s / duration) if r.heading is not None else r
        for r in samples
    )


def test_augmented_markov_design_matches_dense_joint_covariance(spec):
    cfg = spec["calibration"]
    samples = analytic_fixture(spec, amplitude=2.0, seed=1)
    selected, covariances = _preintegrate(samples, 4.0, cfg)
    q0 = quaternion_from_euler_zyx(0.001, -0.002, 0.31)
    a, y, joint = _linear_system(selected, covariances, q0, cfg)
    raw_column = np.zeros(len(y))
    raw_column[3::4] = [r[0].time_s / 4.0 for r in selected]
    dense_drift = np.linalg.solve(np.linalg.cholesky(joint), raw_column)
    blocks = preintegrate_blocks(samples, 4.0, cfg)
    other_a, other_y = whiten_system(blocks, q0, cfg, drift_duration_s=4.0)
    np.testing.assert_allclose(other_a[:, :10], a, rtol=1e-9, atol=2e-8)
    np.testing.assert_allclose(other_a[:, 10], dense_drift, rtol=1e-9, atol=2e-8)
    np.testing.assert_allclose(other_y, y, rtol=1e-9, atol=2e-8)


@pytest.mark.parametrize("mode", ["static", "horizontal"])
@pytest.mark.parametrize("change", [-0.003, 0.0, 0.003])
def test_noiseless_signed_drift_recovery_and_zero_control(spec, mode, change):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False, mode=mode)
    result = identify_drift(
        add_drift(samples, change, 20.0), spec["calibration"], POLICY, duration_s=20.0
    )
    assert abs(result["end_change_rad"] - change) < 1e-8
    assert result["constant_offset_observable"] == (mode == "horizontal")
    expected = "LOCAL_LINEAR_DRIFT_EVIDENCE" if change else "NO_DRIFT_EVIDENCE_IN_THIS_RECORD"
    assert result["status"] == expected
    assert "RENEWED" not in result["action"]


def test_free_yaw_gyro_bias_confounds_drift_in_static_fixture(spec):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False, mode="static")
    selected = preintegrate_blocks(samples, 4.0, spec["calibration"])
    a, _ = whiten_system(
        selected,
        quaternion_from_euler_zyx(0.0, 0.0, 0.3),
        spec["calibration"],
        drift_duration_s=4.0,
    )
    # In static level motion, a constant gyro z bias also produces t/T yaw error.
    nuisance = np.column_stack((a[:, :10], a[:, 10]))
    assert marginal_information(a[:, 10], nuisance, spec["calibration"]) == 0.0


def test_incomplete_missing_aid_and_bad_duration_refused(spec):
    samples = list(analytic_fixture(spec, amplitude=2.0, seed=1, noise=False))
    with pytest.raises(ValueError, match="Incomplete"):
        identify_drift(samples[:100], spec["calibration"], POLICY, duration_s=20.0)
    samples[10] = replace(samples[10], heading=None)
    with pytest.raises(ValueError, match="aid missing"):
        identify_drift(samples, spec["calibration"], POLICY, duration_s=4.0)
    with pytest.raises(ValueError, match="duration"):
        whiten_system([], np.array([1.0, 0.0, 0.0, 0.0]), spec["calibration"], drift_duration_s=0)


def test_metadata_loader_ignores_truth_estimates_and_injected_labels(tmp_path):
    path = tmp_path / "trace.jsonl"
    row = {
        "time_s": 0.0,
        "heading_fix": 0.003,
        "heading_sensor_epoch": "sensor-epoch",
        "imu_gyro": [0.01, 0.0, 0.0],
    }
    path.write_text(json.dumps(row) + "\n")
    expected = load_metadata(path, 20.0, True, True)
    row.update(
        truth_state_audit_only="POISON",
        estimate_state="POISON",
        innovation_records="POISON",
        applied_bias_rad="POISON",
    )
    path.write_text(json.dumps(row) + "\n")
    assert load_metadata(path, 20.0, True, True) == expected


def test_shadow_initialization_uses_actual_instantaneous_gyro(spec):
    samples = analytic_fixture(spec, amplitude=2.0, seed=1, noise=False, mode="static")
    result = shadow_replay(
        samples,
        {0.0: "sensor-epoch"},
        {0.0: (0.0, 0.0, 0.1)},
        application()["certificate"],
        20.0,
        0.0,
    )
    assert result["status"] == "INVALID" and result["accepted_packets"] == 0
    assert "stationary" in result["error"]
