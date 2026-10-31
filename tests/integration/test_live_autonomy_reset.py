"""Real estimated forest first commit and durable numerical reset provenance."""

import json

import pytest

from visualization.__main__ import ResetRun
from visualization.live_autonomy import LiveAutonomyFlight


@pytest.mark.parametrize("screened", [False, True])
def test_operator_reset_closes_formal_estimated_run_after_actual_commit(tmp_path, screened):
    received = []

    def reset_at_boundary(pose):
        received.append(pose)
        raise ResetRun("explicit test operator reset")

    with pytest.raises(ResetRun):
        LiveAutonomyFlight("forest_l2_medium", screened_clearance=screened).run(
            on_sample=reset_at_boundary, output_folder=tmp_path
        )
    assert len(received) == 1
    pose = received[0]
    assert pose.state_index == 1 and pose.sim_time_s == .001
    assert pose.observation_source == "ESTIMATED" and pose.mission_state == "READY"
    assert json.loads(pose.world_json)["forest"]["tree_count"] == 17
    path = next(tmp_path.glob("*/manifest.json"))
    manifest = json.loads(path.read_text())
    assert manifest["status"] == "INTERRUPTED" and manifest["sample_count"] == 1
    assert manifest["physical_state_authority"] == "FORMAL_PYTHON_PLANT"
    assert "explicit test operator reset" in manifest["reason"]
    assert manifest["accepted_controller_sources"] == {"ESTIMATED": 1}
    assert path.with_name("controls.jsonl").read_text()
    assert manifest["continuous_audit"]["interval_count"] == 1
    assert manifest["known_map_protocol"].get("clearance_audit_execution") == (
        "SCREENED_EXACT_CLEARANCE_V1" if screened else None
    )
