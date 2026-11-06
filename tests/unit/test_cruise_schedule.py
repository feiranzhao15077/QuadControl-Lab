"""Schedule uses immutable references and hysteresis, not vehicle speed or truth."""

from types import SimpleNamespace

import numpy as np
import pytest

from controllers.reference import PositionReference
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
