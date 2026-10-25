"""Speed experiments must preserve the prior safety and sensor contract."""

import copy
import hashlib
import json

import numpy as np
import pytest

from navigation.forest import ROOT
from navigation.guarded_forest_development import (
    SPEC_SPEED, configuration, make_mission, specification_path,
)
from navigation.noise_development import run_case


@pytest.mark.parametrize("tag,speed", [("018", 0.18), ("020", 0.20)])
def test_only_reference_speed_and_experiment_identity_change(tag, speed):
    spec = json.loads(SPEC_SPEED.read_text())
    tasks = [t for t in spec["tasks"] if t["reference_speed_mps"] == speed]
    assert len(tasks) == 4
    for task in tasks:
        _, row, protocol, case = configuration(task["id"])
        _, _, baseline, baseline_case = configuration(task["baseline_case_id"])
        assert specification_path(task["id"]) == SPEC_SPEED
        assert case == baseline_case
        assert row["feedback_source"] == "ESTIMATED"
        expected = copy.deepcopy(baseline)
        for key in ("protocol_id", "noise_development_task", "guarded_forest"):
            expected[key] = protocol[key]
        expected["reference_limit_overrides"]["speed_mps"] = speed
        expected["forest_speed_experiment"] = protocol["forest_speed_experiment"]
        assert protocol == expected
        assert protocol["flight_gate_overrides"]["maximum_speed_mps"] == 0.25


@pytest.mark.parametrize("tag,speed", [("018", 0.18), ("020", 0.20)])
def test_actual_reference_increases_speed_without_changing_acceleration_or_jerk(tag, speed):
    _, _, protocol, case = configuration(f"forest_l2_speed_{tag}_medium")
    mission = make_mission(protocol, case)
    plan = mission.navigator.plan
    assert plan.limits == {"speed_mps": speed, "acceleration_mps2": 0.15, "jerk_mps3": 0.3}
    plan.commit(0.0, np.array(case["start_m"]) + [1.0, 0.0, 0.0])
    segment = plan.current
    values = [segment.evaluate(t) for t in np.linspace(0, segment.end_s, 201)]
    peak = max(np.linalg.norm(v.velocity_ref_world_mps) for v in values)
    assert speed - 0.002 <= peak <= speed
    assert max(np.linalg.norm(v.acceleration_ref_world_mps2) for v in values) <= 0.15
    assert max(segment.jerk(t) for t in np.linspace(0, segment.end_s, 201)) <= 0.3
    assert "forest_speed_experiment" not in mission.navigator.protocol
    assert not hasattr(mission.navigator, "world")


def test_speed_run_records_selected_protocol_bytes(monkeypatch, tmp_path):
    # Exercise the shared run entry without stepping a plant or loading Unity.
    import navigation.noise_development as entry

    monkeypatch.setattr(entry, "run_scenario", lambda *a, **k: {"status": "COMPLETED"})
    result = run_case("forest_l2_speed_018_medium", tmp_path, forest=True)
    assert result["noise_protocol_sha256"] == hashlib.sha256(SPEC_SPEED.read_bytes()).hexdigest()
    spec = json.loads(SPEC_SPEED.read_text())
    for name, digest in spec["dependencies"].items():
        assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest
