"""Actual rolling composition must initialize a real estimated plant without changing gates."""

import json

import pytest

from navigation.benchmark import run_scenario
from navigation.guarded_forest_development import configuration
from navigation.rolling import RollingNavigator
from navigation.rolling_forest import RollingForestMission


class FirstCommit(KeyboardInterrupt):
    pass


@pytest.mark.parametrize("role", ["nominal", "stale_depth"])
def test_real_first_commit_retains_old_physical_and_sensor_gates(tmp_path, role):
    mission = RollingForestMission(role)
    assert isinstance(mission.navigator, RollingNavigator)
    original = configuration("forest_l2_medium")[2]
    changed = {k for k in set(mission.protocol) | set(original)
               if mission.protocol.get(k) != original.get(k)}
    assert changed == {"protocol_id", "rolling_experiment", "reachable",
                       "clearance_audit_execution"}
    assert mission.navigator.plan.limits["speed_mps"] == .15
    assert len(mission.world.boxes) == 68

    def stop(sample):
        assert sample.state_index == 1 and sample.observation_source == "ESTIMATED"
        raise FirstCommit("declared first-commit integration boundary")

    with pytest.raises(FirstCommit):
        run_scenario(mission.case["id"], estimated=True, mission=mission,
                     output_root=tmp_path, measurement_noise=mission.protocol["measurement_noise"],
                     on_sample=stop)
    manifest = json.loads(next(tmp_path.glob("*/manifest.json")).read_text())
    assert manifest["status"] == "INTERRUPTED" and manifest["sample_count"] == 1
    assert manifest["observed_navigation"]["rolling"]["commits"] == 0
    assert mission.coordinator.state == "READY"
