"""Actual plant/estimate initialization for both declared curved experimental roles."""

import json

import pytest

from navigation.benchmark import run_scenario
from navigation.curve_mission import CurveCoordinator, CurveMission


@pytest.mark.parametrize("role", ["nominal", "stale_depth"])
def test_actual_first_commit(tmp_path, role):
    mission = CurveMission(role)

    def stop(sample):
        assert sample.state_index == 1 and sample.observation_source == "ESTIMATED"
        raise KeyboardInterrupt("declared curve first-commit diagnostic")

    with pytest.raises(KeyboardInterrupt):
        run_scenario(mission.case["id"], estimated=True, mission=mission, output_root=tmp_path,
                     measurement_noise=mission.protocol["measurement_noise"], on_sample=stop)
    assert isinstance(mission.coordinator, CurveCoordinator)
    m = json.loads(next(tmp_path.glob("*/manifest.json")).read_text())
    assert m["status"] == "INTERRUPTED" and m["sample_count"] == 1
