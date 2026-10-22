"""Clustered forest feasibility and actual foreground-trunk sensor occlusion."""

import copy
import hashlib
import json
import math
from itertools import pairwise

import numpy as np

from navigation.forest import ForestMission, ForestWorld, configuration, specification_path
from navigation.planner import plan_path
from tests.unit.test_mission_safety import ground_views
from tests.unit.test_observed_mapping import capture


def test_level2_preserves_every_existing_mission_parameter():
    first, p1, _ = configuration(1)
    spec, p2, case = configuration(2)
    excluded = {"protocol_id", "forest_spec_sha256", "reachable"}
    assert {k: v for k, v in p1.items() if k not in excluded} == {
        k: v for k, v in p2.items() if k not in excluded
    }
    assert len(spec["trees"]) == 17 > len(first["trees"])
    assert math.dist(case["start_m"], case["goal_m"]) == 10
    nearest = [
        min(math.dist(a["center_xy_m"], b["center_xy_m"]) for b in spec["trees"] if a != b)
        for a in spec["trees"]
    ]
    assert min(nearest) < 1.5 and max(nearest) > 3
    world = ForestWorld(case, p2, spec)
    scene = json.loads(world.payload([case["start_m"], case["goal_m"]])[0])
    assert scene["forest"]["level"] == 2 and scene["forest"]["tree_count"] == 17
    assert scene["forest"]["spec_sha256"] == hashlib.sha256(
        specification_path(2).read_bytes()
    ).hexdigest()
    assert scene["obstacles"] == spec["obstacles"] and len(world.boxes) == 68


def test_clustered_crossing_is_blocked_directly_but_has_a_bounded_detour():
    spec, protocol, case = configuration(2)
    world = ForestWorld(case, protocol, spec)
    assert not world.line_free(case["start_m"], case["goal_m"])
    path = plan_path(world, case["start_m"], case["goal_m"], protocol["planner"])
    assert 10 < path["length_m"] <= protocol["planner"]["maximum_path_length_m"]
    for a, b in pairwise(path["points_enu_m"]):
        assert world.line_free(a, b)
    world.inflation = spec["gates"]["preflight_corridor_inflation_m"]
    corridor = spec["gates"]["preflight_bypass_points_enu_m"]
    assert sum(math.dist(a, b) for a, b in pairwise(corridor)) < 20
    assert all(world.line_free(a, b) for a, b in pairwise(corridor))
    for point in (case["start_m"], case["goal_m"]):
        ground = [*point[:2], 0.11803867]
        assert world.line_free(ground, point, ground_leg=True)
        _, mapping, state = ground_views(spec["obstacles"], tuple(ground))
        assert mapping.bootstrap(protocol["navigation"])
        assert mapping.certify(state.position_world_m, np.array(point), 5)[0]


def test_rear_trunk_cannot_affect_packets_until_viewpoint_exposes_it():
    spec, _protocol, case = configuration(2)
    probe = spec["occlusion_probe"]
    without = copy.deepcopy(case)
    without["obstacles"] = [r for r in case["obstacles"] if r["id"] != probe["hidden_id"]]
    frames, audits, _ = capture(case, probe["origin_enu_m"])
    other, _, _ = capture(without, probe["origin_enu_m"])
    assert any(probe["foreground_id"] in row["first_hit_ids"] for row in audits)
    assert all(probe["hidden_id"] not in row["first_hit_ids"] for row in audits)
    for a, b in zip(frames, other, strict=True):
        assert np.array_equal(a.ranges_m, b.ranges_m)
        assert np.array_equal(a.free_radius_m, b.free_radius_m)
        assert np.array_equal(a.hit_mask, b.hit_mask)
    _, exposed, _ = capture(case, probe["revealed_origin_enu_m"])
    assert any(probe["hidden_id"] in row["first_hit_ids"] for row in exposed)


def test_clusters_stay_outside_the_estimated_navigator_interface():
    spec, protocol, case = configuration(2)
    base = json.loads((specification_path(2).parent / "phase2_truth_navigation.json").read_text())
    mission = ForestMission(spec, protocol, case, True, base)
    assert not {
        "forest", "trees", "obstacles", "reachable", "occlusion_probe",
        "preflight_bypass_points_enu_m",
    } & (
        mission.navigator.protocol.keys()
    )
    assert not hasattr(mission.navigator, "world")
    assert mission.navigator.source == "ESTIMATED"
