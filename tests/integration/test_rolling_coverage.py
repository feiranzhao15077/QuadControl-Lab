"""Fresh physical initialization for each predeclared coverage task."""

import json

import pytest

from navigation.benchmark import run_scenario
from navigation.rolling_coverage import CoverageMission


@pytest.mark.parametrize("task,trees", [("rolling-l2-seed2", 17), ("rolling-l2-seed3", 17),
                                       ("rolling-l1-layout", 7), ("rolling-l2-denied", 17)])
def test_coverage_first_real_commit(tmp_path, task, trees):
    mission = CoverageMission(task)
    assert len(mission.world.spec["trees"]) == trees

    def stop(sample):
        assert sample.state_index == 1 and sample.observation_source == "ESTIMATED"
        raise KeyboardInterrupt("declared first-commit diagnostic")

    with pytest.raises(KeyboardInterrupt):
        run_scenario(task, estimated=True, mission=mission, output_root=tmp_path,
                     measurement_noise=mission.protocol["measurement_noise"], on_sample=stop)
    m = json.loads(next(tmp_path.glob("*/manifest.json")).read_text())
    assert m["status"] == "INTERRUPTED" and m["sample_count"] == 1
