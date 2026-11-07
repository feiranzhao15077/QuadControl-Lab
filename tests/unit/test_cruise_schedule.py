"""Schedule uses immutable references and hysteresis, not vehicle speed or truth."""

from types import SimpleNamespace

import numpy as np
import pytest

from controllers.reference import PositionReference
from core.contracts.depth_measurement import calibration
from navigation.cruise_schedule import CruiseScheduleNavigator


def test_hysteresis_and_ownership_do_not_depend_on_vehicle_state():
    nav = object.__new__(CruiseScheduleNavigator)
    nav.async_settings = {"lead_physics_steps": 200}
    nav.schedule = {"retained_peak_speed_fraction": 0.9, "minimum_ownership_s": 0.5}
    nav.rolling = {"splice_fraction": 0.55}
    nav.active_splices = 1
    nav.schedule_segment = None
    nav.future_peak_speed = 0.0
    speed = [1.0]
    times = []

    def reference(t):
        times.append(t)
        return PositionReference(np.zeros(3), 0.0, np.array([speed[0], 0.0, 0.0]), np.zeros(3))

    segment = SimpleNamespace(start_s=0.0, duration_s=4.0, evaluate=reference)

    def step(t):
        return SimpleNamespace(time_s=t, dt_physics_s=0.001)

    assert not nav.ready(step(0.1), segment)[0]
    speed[0] = 0.85
    assert not nav.ready(step(0.4), segment)[0]
    assert nav.ready(step(0.5), segment)[0]
    np.testing.assert_allclose(times, [0.3, 0.6, 0.7], atol=1e-15, rtol=0.0)
    # A new certified curve must establish its own peak, not inherit the old one.
    newer = SimpleNamespace(start_s=0.5, duration_s=4.0, evaluate=reference)
    assert not nav.ready(step(1.0), newer)[0]
    assert nav.future_peak_speed == 0.85

    nav.schedule["speed_peak_scope"] = "CHAIN"
    nav.future_peak_speed = 1.0
    another = SimpleNamespace(start_s=1.0, duration_s=4.0, evaluate=reference)
    assert nav.ready(step(1.5), another)[0]
    assert nav.future_peak_speed == 1.0


def test_invalid_schedule_rejected_before_any_broker_creation():
    with pytest.raises(ValueError, match="Invalid reference-speed"):
        CruiseScheduleNavigator(
            schedule={"retained_peak_speed_fraction": 1.0, "minimum_ownership_s": 0.5}
        )


def test_composition_reuses_one_broker_and_keeps_the_original_endpoints(monkeypatch):
    from navigation import async_curve
    from tools.accept_cruise_schedule import SPEC, make_mission, read

    brokers = []

    class Broker:
        def __init__(self, **kwargs):
            brokers.append(self)

        def close(self):
            pass

    monkeypatch.setattr(async_curve, "ProposalProcess", Broker)
    spec = read(SPEC)
    mission = make_mission(spec, spec["tasks"][0])
    assert len(brokers) == 1 and mission.navigator.broker is brokers[0]
    assert mission.case["start_m"] == [-3.0, 0.0, 2.5]
    assert mission.case["goal_m"] == [3.0, 0.0, 2.5]
    assert mission.navigator.async_settings["targets_enu_m"] == spec["targets_enu_m"]


def test_forward_reserve_uses_current_measured_volume_and_never_promotes_stale_data():
    nav = object.__new__(CruiseScheduleNavigator)
    nav.schedule = {"visibility_guard_horizon_s": 0.4}
    nav.front = {"maximum_age_s": 0.075, "probe_radius_m": 0.03}
    nav.sight = {
        "control_period_s": 0.01,
        "active_planning_budget_s": 0.1,
        "forward_reserve_m": 0.16,
    }
    nav.continuous = {"minimum_reference_speed_mps": 0.02}
    nav.map = SimpleNamespace(margin=0.15)
    nav.camera_bounds = calibration(
        {"width": 12, "height": 8, "horizontal_fov_deg": 120, "vertical_fov_deg": 120}
    )[:4]
    nav.active_curve_proof = {
        "motion_bounds": {"speed_mps": 1.0},
        "brake_family_bounds": {"speed_mps": 0.8},
        "stop_duration_s": 3.25,
    }
    packet = SimpleNamespace(timestamp_s=0.0, sequence=7, free_radius_m=np.full(96, 6.0))
    nav.latest_front = packet, np.array([0.0, 0.0, 2.5]), np.eye(3)
    step = SimpleNamespace(time_s=0.03)
    direction = [np.array([1.0, 0.0, 0.0])]
    segment = SimpleNamespace(
        end_s=10.0,
        evaluate=lambda t: PositionReference(
            np.array([0.0, 0.0, 2.5]), 0.0, direction[0], np.zeros(3)
        ),
    )
    assert nav.forward_reserve(step, segment)["outcome"] == "MEASURED_FORWARD_RESERVE"
    direction[0] = np.array([np.cos(np.deg2rad(70.0)), np.sin(np.deg2rad(70.0)), 0.0])
    result = nav.forward_reserve(step, segment)
    assert result["outcome"] == "PREDICTED_FORWARD_RESERVE_LOSS"
    assert result["frame_sequence"] == 7
    assert result["time_s"] == pytest.approx(0.43, abs=1e-15)
    packet.timestamp_s = -1.0
    assert nav.forward_reserve(step, segment)["outcome"] == "MEASUREMENT_UNAVAILABLE"
    nav.latest_front = None
    assert nav.forward_reserve(step, segment)["outcome"] == "MEASUREMENT_UNAVAILABLE"
