"""Patrol sequence and independent geometry probes, separate from physical evidence."""

import json
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from navigation.forest import canonical
from navigation.full_mission import configuration as base_configuration
from navigation.mission import MissionCoordinator
from navigation.patrol import SPEC, PatrolMission, configuration
from tests.unit.test_mission_safety import ground_views


def build():
    spec, protocol, case = configuration()
    base = json.loads(SPEC.with_name("phase2_truth_navigation.json").read_text())
    mission = PatrolMission(spec, protocol, case, True, base)
    mission.reference(np.array([*case["start_m"][:2], 0.11803867]), base)
    return mission


def test_patrol_inherits_envelope_and_excludes_truth_from_navigation():
    spec, protocol, case = configuration()
    base = base_configuration()
    excluded = {
        "protocol_id",
        "frozen_before_first_experiment",
        "reachable",
        "forest_spec_sha256",
        "patrol",
    }
    assert {k: v for k, v in protocol.items() if k not in excluded} == {
        k: v for k, v in base.items() if k not in excluded
    }
    mission = build()
    nav = mission.navigator
    assert not {"patrol", "trees", "obstacles", "reachable"} & nav.protocol.keys()
    assert not hasattr(nav, "world")
    scene = json.loads(mission.world_json)
    assert scene["obstacles"] == spec["obstacles"]
    assert scene["patrol"]["target_id"] == "inspection-1"
    assert case["start_m"] == case["goal_m"]


def test_default_single_goal_still_certifies_and_lands():
    nav = SimpleNamespace(
        source="ESTIMATED",
        plan=SimpleNamespace(time=450, arrivals=[], goal=np.array([1.0, 2.0, 2.5])),
    )
    c = MissionCoordinator(nav, {}, np.zeros(3), 0.1)
    calls = []
    c._certify = lambda step, start, target, kind: calls.append((start.copy(), target.copy(), kind))
    c._move = lambda step, target, phase: calls.append((target.copy(), phase))
    c.goal_reached(SimpleNamespace(time_s=1.0), None)
    assert np.array_equal(calls[0][0], [1.0, 2.0, 2.5])
    assert np.array_equal(calls[0][1], [1.0, 2.0, 0.1])
    assert calls[0][2] == calls[1][1] == "LAND"


def test_dwell_resets_on_bad_sample_and_keeps_cumulative_map_and_budget():
    mission = build()
    c, nav = mission.coordinator, mission.navigator
    mapping = nav.map
    nav.plans, nav.executed_reference_length = 4, 4.0
    nav.visits[(-3.0, -2.0, 2.5)] = 1
    nav.committed_points.append([-3.0, 1.0, 2.5])
    nav.plan.hold = replace(nav.plan.hold, end_m=nav.plan.goal.copy())
    initial_points = canonical(nav.committed_points)
    events = []
    c.event = events.append

    def sample(t, speed=0.0, error=0.0):
        c.goal_reached(
            SimpleNamespace(time_s=t),
            SimpleNamespace(
                position_world_m=nav.plan.goal + np.array([error, 0.0, 0.0]),
                velocity_world_mps=np.array([speed, 0.0, 0.0]),
            ),
        )

    for i in range(201):
        sample(i * 0.01)
    sample(2.01, speed=0.03)
    for i in range(202, 502):
        sample(i * 0.01)
    assert c.target_index == 0
    sample(5.02)
    assert c.target_index == 1 and c.inspections == ["inspection-1"]
    assert nav.map is mapping and nav.plans == 4 and nav.executed_reference_length == 4.0
    assert canonical(nav.committed_points) == initial_points
    assert nav.visits == {(-3.0, 1.0, 2.5): 1}
    assert not any(e["kind"] == "mission_corridor" for e in events)
    assert c.report()["patrol"]["map_reset_count"] == 0


def test_missing_observation_time_cannot_count_as_continuous_dwell():
    mission = build()
    c, nav = mission.coordinator, mission.navigator
    state = SimpleNamespace(position_world_m=nav.plan.goal.copy(), velocity_world_mps=np.zeros(3))
    c.goal_reached(SimpleNamespace(time_s=0.0), state)
    c.goal_reached(SimpleNamespace(time_s=3.0), state)
    assert c.target_index == 0 and c.dwell_start == 3.0


def test_landing_is_reachable_only_after_all_inspections_and_home_dwell():
    mission = build()
    c, nav = mission.coordinator, mission.navigator
    land_calls = []
    c._certify = lambda *args: land_calls.append(args[-1])
    c._move = lambda *args: land_calls.append(args[-1])
    for index in range(4):
        nav.plan.hold = replace(nav.plan.hold, end_m=nav.plan.goal.copy())
        state = SimpleNamespace(
            position_world_m=nav.plan.goal.copy(), velocity_world_mps=np.zeros(3)
        )
        for tick in range(301):
            c.goal_reached(SimpleNamespace(time_s=index * 4.0 + tick * 0.01), state)
        if index < 3:
            assert not land_calls and len(c.inspections) == index + 1
    assert land_calls == ["LAND", "LAND"]
    assert [r["target_id"] for r in c.target_events] == [
        "inspection-1", "inspection-2", "inspection-3", "home"
    ]


def stationary_patrol_probe():
    mission = build()
    nav = mission.navigator
    _spec, protocol, case = configuration()
    ground = (*case["start_m"][:2], 0.11803867)
    _, mapping, state = ground_views(case["obstacles"], ground, nav.map)
    assert mapping.bootstrap(protocol["navigation"])
    point = np.array(case["start_m"])
    assert mapping.certify(state.position_world_m, point, 5)[0]
    mapping.spheres.append((point.copy(), mapping.radius))
    legs = []
    for target in protocol["patrol"]["targets"]:
        nav.plan.goal = np.array(target["position_enu_m"])
        nav.visits = {tuple(point): 1}
        before = nav.plans
        for _i in range(24):
            _, _, state = ground_views(case["obstacles"], tuple(point), mapping)
            if np.linalg.norm(point - nav.plan.goal) < 1e-10:
                break
            nav._replan(SimpleNamespace(time_s=float(nav.plans)), point, state)
            point = nav.plan.hold.end_m.copy()
        else:
            raise AssertionError("Stationary probe did not reach target")
        legs.append(
            {"target": target["id"], "plans": nav.plans - before, "endpoint": point.tolist()}
        )
    return mission, legs


def test_all_patrol_legs_have_sensor_certified_progress_and_cumulative_budget():
    mission, legs = stationary_patrol_probe()
    assert all(r["plans"] >= 4 for r in legs)
    assert 16.0 <= mission.navigator.executed_reference_length <= 20.0
    assert np.array_equal(legs[-1]["endpoint"], mission.case["start_m"])
