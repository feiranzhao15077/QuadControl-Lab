"""Explicit async composition and its configuration/display identity."""

import argparse
from types import SimpleNamespace

import pytest

from navigation import async_curve_mission
from visualization import live_autonomy
from visualization.__main__ import ViewerSession


def test_async_option_requires_speed_tier_and_is_explicit(tmp_path):
    with pytest.raises(ValueError, match="Async rolling requires"):
        live_autonomy.LiveAutonomyFlight("forest_l1_medium", async_rolling=True)
    with pytest.raises(ValueError, match="Async rolling requires"):
        ViewerSession(argparse.Namespace(source=None, autoplay=False, async_rolling=True), object())
    old = live_autonomy.LiveAutonomyFlight(
        "forest_l1_medium", curve_speed_100=True, prepared_inertia=True
    )
    new = live_autonomy.LiveAutonomyFlight(
        "forest_l1_medium", curve_speed_100=True, async_rolling=True
    )
    assert not old.async_rolling and new.async_rolling
    assert new.prepared_inertia and new.reuse_depth_crosses and new.prepared_state_imu
    assert old.configuration_sha256 != new.configuration_sha256
    assert new.curve_display(0.0)["model"] == "OBSERVED_FUTURE_JOIN_PROCESS_V1"
    assert new.task.waypoints == old.task.waypoints


def test_each_live_run_composes_the_frozen_async_mission(monkeypatch, tmp_path):
    instances = []

    class Mission:
        def __init__(self, tier, task, base, continuous, sight, **options):
            assert tier["protocol_id"] == "m5-observed-async-future-curve-v6"
            assert options["role"] == "nominal"
            assert len(options["async_settings"]["targets_enu_m"]) == 3
            self.case = {"id": task["id"]}
            self.world = SimpleNamespace(boxes=())
            self.protocol = {}
            instances.append(self)

    def runner(case_id, **kwargs):
        assert kwargs["estimated"] and kwargs["mission"] is instances[-1]
        assert case_id == "curve-100-sparse-original-start"
        return {"status": "COMPLETED"}

    monkeypatch.setattr(async_curve_mission, "AsyncCurveMission", Mission)
    monkeypatch.setattr(live_autonomy, "run_scenario", runner)
    flight = live_autonomy.LiveAutonomyFlight(
        "forest_l1_medium", curve_speed_100=True, async_rolling=True
    )
    for i in range(2):
        assert flight.run(on_sample=lambda sample: None, output_folder=tmp_path / str(i)) == {
            "status": "COMPLETED"
        }
    assert instances[0] is not instances[1]
    assert flight.speed_spec["protocol_id"] == "m5-curve-speed-100-sparse-original-start-v1"
