"""Selection, covariance prediction and raw-only primary loader invariants."""

import json
from types import SimpleNamespace

import pytest

from navigation.heading_calibration_design import CalibrationPlan, nominal_sensors, predict_windows
from navigation.heading_calibration_endurance import (
    IndependentTrialCutoff,
    load_primary_sensors,
    predict_tradeoff,
    select_current,
)
from tools.study_heading_observability import SPEC


def test_current_selection_never_substitutes_hypothetical_sensor():
    rows = [
        {"profile": "half_position", "precision_pass": True, "end_s": 4},
        {"profile": "current", "precision_pass": False, "end_s": 8},
    ]
    assert select_current(rows) is None
    rows += [
        {"profile": "current", "precision_pass": True, "end_s": 12},
        {"profile": "current", "precision_pass": True, "end_s": 16},
    ]
    assert select_current(rows)["end_s"] == 12


def test_tradeoff_agrees_with_existing_prediction_and_lower_noise():
    cfg = json.loads(SPEC.read_text())["calibration"]
    plan = CalibrationPlan([0.0, 0.0, 2.5], 0.35, 1, 4.15)
    samples = nominal_sensors(plan, cfg, 0.005)
    profiles = [
        {"id": "current", "position_std_m": 0.005},
        {"id": "half", "position_std_m": 0.0025},
    ]
    a = predict_tradeoff(samples, cfg, [(1, plan.time)], profiles)
    b = predict_windows(samples, cfg, [plan.time])[0]
    assert a[0]["predicted_local_95_halfwidth_rad"] == pytest.approx(
        b["predicted_local_95_halfwidth_rad"], rel=1e-12
    )
    assert a[1]["predicted_local_95_halfwidth_rad"] <= a[0]["predicted_local_95_halfwidth_rad"]


def test_primary_loader_discards_truth_estimates_and_bias(tmp_path):
    row = {
        "time_s": 0.0,
        "position_fix": [1.0, 2.0, 3.0],
        "heading_fix": 0.3,
        "imu_specific_force": [0.0, 0.0, 9.80665],
        "integrated_interval_s": 0.0,
        "delta_velocity_body_mps": None,
        "delta_angle_body_rad": None,
    }
    path = tmp_path / "trace.jsonl"
    path.write_text(json.dumps(row) + "\n")
    a = load_primary_sensors(path)
    row.update(
        truth_state_audit_only="POISON",
        estimate_state="POISON",
        innovation_records="POISON",
        injected_bias_rad="POISON",
    )
    path.write_text(json.dumps(row) + "\n")
    assert a == load_primary_sensors(path)
    row["position_fix_time_s"] = -0.05
    path.write_text(json.dumps(row) + "\n")
    with pytest.raises(ValueError, match="epoch"):
        load_primary_sensors(path)


def test_numeric_cutoff_stops_only_after_committed_limit_violation():
    cutoff = IndependentTrialCutoff(
        {
            "maximum_speed_mps": 0.25,
            "maximum_airborne_acceleration_mps2": 0.5,
            "maximum_tracking_error_m": 0.1,
        }
    )
    sample = SimpleNamespace(
        sim_time_s=0.001,
        velocity_enu_mps=(0.0, 0.0, 0.0),
        position_enu_m=(0.1, 0.0, 2.5),
        reference_enu_m=(0.0, 0.0, 2.5),
    )
    assert cutoff(sample) is None
    sample.sim_time_s, sample.position_enu_m = 0.002, (0.10001, 0.0, 2.5)
    with pytest.raises(RuntimeError, match="maximum_tracking_error_m"):
        cutoff(sample)
    assert cutoff.violation["committed_time_s"] == 0.002
    assert not hasattr(cutoff, "plant")
