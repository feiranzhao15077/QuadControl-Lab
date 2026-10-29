"""Global reference bounds, flatness directions and predicted-information gauge."""

import json

import numpy as np
import pytest

from navigation.heading_calibration_design import (
    CalibrationPlan,
    analytic_limits,
    flatness_rotation,
    nominal_sensors,
    predict_windows,
    segment_duration,
)
from navigation.reference import Segment
from tools.study_heading_observability import SPEC


@pytest.mark.parametrize("distance", [0.15, 0.35, 0.7])
def test_analytic_bounds_dominate_dense_reference_derivatives(distance):
    limits = {"speed_mps": 0.18, "acceleration_mps2": 0.15, "jerk_mps3": 0.3}
    duration = segment_duration(distance, limits, 0.05)
    bounds = analytic_limits(distance, duration)
    segment = Segment(0.0, duration, np.zeros(3), np.array([distance, 0.0, 0.0]), "NAVIGATE")
    assert all(bounds[k] <= limits[k] + 1e-12 for k in bounds)
    for t in np.linspace(0.0, duration, 501):
        ref = segment.evaluate(t)
        assert np.linalg.norm(ref.velocity_ref_world_mps) <= bounds["speed_mps"] + 1e-12
        assert (
            np.linalg.norm(ref.acceleration_ref_world_mps2) <= bounds["acceleration_mps2"] + 1e-12
        )
        assert segment.jerk(t) <= bounds["jerk_mps3"] + 1e-12


def test_plan_returns_to_center_with_c2_joins_and_no_state_handle():
    plan = CalibrationPlan([1.0, 2.0, 2.5], 0.35, 2, 4.15)
    for a, b in zip(plan.segments[:-1], plan.segments[1:], strict=True):
        x, y = a.evaluate(a.end_s), b.evaluate(b.start_s)
        for key in (
            "position_ref_world_m",
            "velocity_ref_world_mps",
            "acceleration_ref_world_mps2",
        ):
            np.testing.assert_allclose(getattr(x, key), getattr(y, key), atol=1e-12)
    np.testing.assert_allclose(plan.position, [1.0, 2.0, 2.5])
    assert not hasattr(plan, "plant")


def test_flatness_thrust_axis_points_along_required_force():
    acceleration = np.array([0.12, -0.08, 0.0])
    r = flatness_rotation(acceleration, 9.80665)
    np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-12)
    force = acceleration + np.array([0.0, 0.0, 9.80665])
    np.testing.assert_allclose(r[:, 2], force / np.linalg.norm(force), atol=1e-12)


def test_predicted_hover_unobservable_and_excitation_adds_information():
    cfg = json.loads(SPEC.read_text())["calibration"]
    cfg["sample_period_s"] = 0.05
    hover = CalibrationPlan([0.0, 0.0, 2.5], 0.0, 1, 1.0)
    moving = CalibrationPlan([0.0, 0.0, 2.5], 0.35, 1, 4.15)
    a = predict_windows(nominal_sensors(hover, cfg, 0.005), cfg, [hover.time])[0]
    b = predict_windows(nominal_sensors(moving, cfg, 0.005), cfg, [moving.time])[0]
    assert a["predicted_local_95_halfwidth_rad"] is None
    assert b["information_rad_minus2"] > a["information_rad_minus2"]
