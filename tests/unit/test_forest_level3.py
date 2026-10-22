"""Geometry-only stationary sensor probes; never a substitute for physical flight."""

import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from navigation.forest import ForestMission
from navigation.forest import configuration as level_configuration
from navigation.forest_challenge import SPEC, configuration
from navigation.online import NavigationRejected
from navigation.planner import PlanningRejected, plan_path
from tests.unit.test_mission_safety import ground_views


def stationary_planning_probe(case_id):
    """Probe sensor certificates at endpoints; no time, control or plant acceptance."""
    spec, protocol, case = configuration(case_id)
    base = json.loads((SPEC.parent / "phase2_truth_navigation.json").read_text())
    mission = ForestMission(spec, protocol, case, True, base)
    nav = mission.navigator
    ground = (*case["start_m"][:2], 0.11803867)
    _, mapping, state = ground_views(case["obstacles"], ground, nav.map)
    assert mapping.bootstrap(protocol["navigation"])
    point = np.array(case["start_m"])
    assert mapping.certify(state.position_world_m, point, 5)[0]
    mapping.spheres.append((point.copy(), mapping.radius))
    for index in range(36):
        _, _, state = ground_views(case["obstacles"], tuple(point), mapping)
        if np.linalg.norm(point - nav.plan.goal) < 1e-10:
            return mission, "COMPLETED"
        try:
            nav._replan(SimpleNamespace(time_s=float(index)), point, state)
        except NavigationRejected as error:
            return mission, str(error)
        point = nav.plan.hold.end_m.copy()
    return mission, "PROBE_LIMIT"


@pytest.mark.parametrize("case_id", ["slalom", "dead_end", "sealed"])
def test_level3_preserves_existing_models_and_excludes_scene_metadata(case_id):
    _, previous, _ = level_configuration(2)
    spec, protocol, case = configuration(case_id)
    excluded = {"protocol_id", "forest_spec_sha256", "forest_catalog_sha256", "reachable"}
    assert {k: v for k, v in previous.items() if k not in excluded} == {
        k: v for k, v in protocol.items() if k not in excluded
    }
    base = json.loads((SPEC.parent / "phase2_truth_navigation.json").read_text())
    mission = ForestMission(spec, protocol, case, True, base)
    scene = json.loads(mission.world_json)
    assert scene["obstacles"] == spec["obstacles"]
    assert scene["forest"]["level"] == 3
    assert len(scene["obstacles"]) == 4 * len(spec["trees"])
    assert not {"cases", "trees", "obstacles", "forest_catalog_sha256", "expected_terminal"} & (
        mission.navigator.protocol.keys()
    )
    assert not hasattr(mission.navigator, "world")


def test_slalom_has_opposing_turns_and_measurement_certified_progress():
    mission, result = stationary_planning_probe("slalom")
    assert result == "COMPLETED", (result, mission.navigator.committed_points)
    points = mission.navigator.committed_points
    assert any(
        p[1] >= 0.75 and any(q[1] <= -0.75 for q in points[i + 1 :]) for i, p in enumerate(points)
    )
    assert mission.navigator.executed_reference_length < 20


def test_local_dead_end_is_entered_then_left_before_reaching_goal():
    mission, result = stationary_planning_probe("dead_end")
    assert result == "COMPLETED", (result, mission.navigator.committed_points)
    points = mission.navigator.committed_points
    assert any(
        p[0] >= -1.5 and abs(p[1]) <= 0.5 and any(q[0] <= -2.5 for q in points[i + 1 :])
        for i, p in enumerate(points)
    ), points
    assert mission.navigator.executed_reference_length < 20


def test_sealed_trees_admit_launch_but_no_route_and_reject_before_motion():
    mission, result = stationary_planning_probe("sealed")
    assert result == "NO_CERTIFIED_PROGRESS", (result, mission.navigator.committed_points)
    assert mission.navigator.plans == 0 and mission.navigator.failed_scans == 3
    with pytest.raises(PlanningRejected, match="NO_PATH"):
        plan_path(
            mission.world,
            mission.case["start_m"],
            mission.case["goal_m"],
            mission.protocol["planner"],
        )
    assert math.isclose(mission.navigator.executed_reference_length, 0)
