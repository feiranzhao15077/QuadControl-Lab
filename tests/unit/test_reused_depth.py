"""Reused-cross sensor retains scan order, ties and support-plane semantics."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from core.state import stationary_state
from navigation.reused_depth import ReusedScreenedDepth
from navigation.screened_depth import ScreenedDepth
from simulation.clock import SimulationStep
from tests.unit.test_sensor_context import _committed_at_t0


@pytest.mark.parametrize("layout", ["empty", "ties", "camera_plane", "inside"])
def test_prepared_sensor_matches_all_six_views_and_roll(layout):
    root = Path(__file__).resolve().parents[2]
    settings = json.loads((root / "configs/autonomy/phase5_observed_map.json").read_bytes())[
        "sensor"
    ]
    settings = {**settings, "scan_roll_pattern_deg": [0.0, 17.0]}
    bounds = {
        "empty": [],
        "ties": [((1.0, -0.2, 1.0), (1.4, 0.2, 3.0))] * 2,
        "camera_plane": [((-0.1, 0.4, 1.0), (0.1, 0.8, 3.0))],
        "inside": [((-0.1, -0.1, 1.9), (0.1, 0.1, 2.1))],
    }[layout]
    world = SimpleNamespace(
        low=(-5.0, -5.0, 0.0),
        high=(5.0, 5.0, 5.0),
        boxes=tuple(
            SimpleNamespace(id=str(i), low=low, high=high) for i, (low, high) in enumerate(bounds)
        ),
    )
    cameras = [cls(world, settings, -1.0) for cls in (ScreenedDepth, ReusedScreenedDepth)]
    state = _committed_at_t0(stationary_state(altitude_m=2.0), object())
    step = SimulationStep(0, 0.0, 0.001)
    with np.errstate(invalid="ignore"):
        for _ in range(12):
            packets = [camera.sample(step, state).document() for camera in cameras]
            assert json.dumps(packets[0], sort_keys=True) == json.dumps(packets[1], sort_keys=True)
            assert cameras[0].latest_audit == cameras[1].latest_audit
    for camera in cameras:
        with pytest.raises(RuntimeError, match="current scheduler"):
            camera.sample(SimulationStep(1, 0.001, 0.001), state)


def test_viewer_reuse_is_explicit_and_includes_prepared_state_imu():
    from visualization.live_autonomy import LiveAutonomyFlight

    with pytest.raises(ValueError, match=r"requires the 1\.0"):
        LiveAutonomyFlight("forest_l1_medium", reuse_depth_crosses=True)
    old = LiveAutonomyFlight("forest_l1_medium", curve_speed_100=True, prepared_state_imu=True)
    new = LiveAutonomyFlight("forest_l1_medium", curve_speed_100=True, reuse_depth_crosses=True)
    assert not old.reuse_depth_crosses and new.reuse_depth_crosses
    assert new.prepared_state_imu
    assert old.configuration_sha256 != new.configuration_sha256
