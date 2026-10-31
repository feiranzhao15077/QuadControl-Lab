"""Actual custom-mission composition stops only at a committed diagnostic boundary."""

import hashlib
import json

import pytest

from navigation.operator_task import validate_task
from visualization.__main__ import ResetRun
from visualization.live_autonomy import LiveAutonomyFlight


@pytest.mark.parametrize("points", [[[-4, 0, 2.5], [-5, 0, 2.5]], [[5, 0, 2.5]]])
def test_operator_mission_uses_ordered_goals_and_keeps_original_geometry(tmp_path, points):
    task = validate_task({"schema": "quadcontrol.mission-task.v1", "waypoints": [
        {"position_enu_m": p} for p in points
    ]}, start=(-5, 0, 2.5))
    flight = LiveAutonomyFlight("forest_l2_medium", screened_clearance=True,
                               mission_task=task, source_request_id="integration-request")
    received = []

    def stop(sample):
        received.append(sample)
        raise ResetRun("declared first-commit integration stop")

    with pytest.raises(ResetRun):
        flight.run(on_sample=stop, output_folder=tmp_path)
    assert len(received) == 1 and received[0].state_index == 1
    assert received[0].scenario_id == "operator-" + task.sha256[:16]
    assert received[0].observation_source == "ESTIMATED"
    assert flight.mission.coordinator.nav.plan.goal.tolist() == points[0]
    scene = json.loads(received[0].world_json)
    assert scene["forest"]["tree_count"] == 17
    assert scene["forest"]["landing_center_enu_m"] == [*points[-1][:2], 0.0]
    path = next(tmp_path.glob("*/manifest.json"))
    manifest = json.loads(path.read_text())
    assert manifest["status"] == "INTERRUPTED"
    assert manifest["continuous_audit"]["interval_count"] == 1
    assert manifest["accepted_controller_sources"] == {"ESTIMATED": 1}
    stored = json.loads(path.with_name("operator-task.json").read_text())
    assert stored["sha256"] == task.sha256 and stored["source_request_id"] == "integration-request"
    spec = path.with_name("operator-scene-spec.json").read_text().strip()
    assert hashlib.sha256(spec.encode()).hexdigest() == scene["forest"]["spec_sha256"]
    progress = flight.task_display(False)
    assert progress["completed_count"] == 0 and progress["target_index"] == 0
