"""Geometry, continuous-interval and planning boundary risks, independent of flight outcomes."""

import copy
import math
from itertools import pairwise

import numpy as np
import pytest

from navigation.known_map import BrakingPlan, configuration, prepare
from navigation.planner import PlanningRejected, plan_path
from navigation.world import Box, ContinuousAudit, World, intersects, segment_box_distance
from visualization.protocol import PoseSample


def test_segment_tunneling_and_parallel_tangency():
    box = Box("test", (0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    assert intersects((-1, 0.5, 0.5), (2, 0.5, 0.5), box)
    assert segment_box_distance((-1, 0.5, 0.5), (2, 0.5, 0.5), box) == 0
    assert intersects((-1, 1, 0.5), (2, 1, 0.5), box)
    assert not intersects((-1, 1.01, 0.5), (2, 1.01, 0.5), box)
    assert segment_box_distance((-1, 1.01, 0.5), (2, 1.01, 0.5), box) == pytest.approx(0.01)
    assert segment_box_distance((-1, -1, 0.5), (-0.1, -0.1, 0.5), box) == pytest.approx(
        math.sqrt(0.02)
    )


@pytest.mark.parametrize("name", ["block_detour", "wide_passage", "overflight"])
def test_plans_are_deterministic_and_continuously_clear(name):
    protocol = configuration()
    case = next(case for case in protocol["reachable"] if case["id"] == name)
    mission = prepare(case, protocol)
    repeat = prepare(case, protocol)
    assert mission.planning["points_enu_m"] == repeat.planning["points_enu_m"]
    assert mission.world_sha256 == repeat.world_sha256
    points = mission.planning["points_enu_m"]
    assert all(mission.world.line_free(a, b) for a, b in pairwise(points))
    if name == "overflight":
        assert max(point[2] for point in points) > 2.2
    if name == "block_detour":
        assert any(abs(point[1]) > 1.9 for point in points)


@pytest.mark.parametrize("index", range(5))
def test_frozen_planner_rejections(index):
    protocol = configuration()
    rejection = protocol["rejections"][index]
    case = copy.deepcopy(
        next(case for case in protocol["reachable"] if case["id"] == rejection["template"])
    )
    case.update(rejection)
    with pytest.raises(PlanningRejected) as caught:
        prepare(case, protocol)
    assert caught.value.reason == rejection["expected"]


def test_dense_curve_bound_catches_bulge_with_safe_endpoints():
    protocol = configuration()
    case = {
        "id": "bulge",
        "obstacles": [{"id": "wall", "min_enu_m": [0, -1, 0], "max_enu_m": [1, 1, 5]}],
    }
    world = World(case, protocol)
    audit = ContinuousAudit(world)
    # Endpoints lie 0.65 m from the surface after radius; the Hermite curve bows
    # toward the wall. Endpoint-only checking would accept this interval.
    audit.start = np.array([-1.0, 0, 2])
    audit.stages = [np.array([6.0, 0, 0]), np.zeros(3), np.zeros(3), np.array([-6.0, 0, 0])]
    with pytest.raises(RuntimeError, match="clearance violation"):
        audit.committed(0, np.array([-1.0, 0, 2, 0, 0, 0]), 1.0)
    assert audit.violations == 1


def test_braking_profile_is_c2_and_within_frozen_derivative_limits():
    protocol = configuration()
    base = {"dt_outer_s": 0.05}
    plan = BrakingPlan(np.array([-5.0, -5.0, 2.0]), base, protocol["braking"])
    for before, after in pairwise(plan.segments):
        a, b = before.evaluate(before.end_s), after.evaluate(after.start_s)
        for name in (
            "position_ref_world_m",
            "velocity_ref_world_mps",
            "acceleration_ref_world_mps2",
        ):
            assert np.allclose(getattr(a, name), getattr(b, name), atol=1e-14, rtol=0)
    for segment in plan.segments:
        for time in np.linspace(segment.start_s, segment.end_s, 51):
            ref = segment.evaluate(time)
            assert np.linalg.norm(ref.velocity_ref_world_mps) <= 0.3 + 1e-12
            assert np.linalg.norm(ref.acceleration_ref_world_mps2) <= 0.5
            assert segment.jerk(time) <= 0.3 + 1e-12


def test_vehicle_display_envelope_has_geometric_reserve():
    # Rotor centers/discs, body box, nose box and four feet of the declared viewer.
    assert math.hypot(math.sqrt(2) * 0.177 + 0.07, 0.033) < 0.35
    assert math.sqrt(0.13**2 + 0.045**2 + 0.085**2) < 0.35
    assert math.sqrt(0.225**2 + 0.0475**2 + 0.04**2) < 0.35
    assert math.sqrt(2 * 0.16**2 + 0.12**2) < 0.35


def test_inflation_is_conservative_at_box_corners():
    protocol = configuration()
    case = protocol["reachable"][0]
    world = World(case, protocol)
    point = (-1.59, -1.89, 2.0)
    assert segment_box_distance(point, point, world.boxes[0]) > world.inflation
    assert not world.line_free(point, point)
    with pytest.raises(ValueError, match="lattice"):
        plan_path(world, [-3.01, 0, 2], case["goal_m"], protocol["planner"])


def test_display_rejects_geometry_mutation_under_original_identity():
    protocol = configuration()
    mission = prepare(protocol["reachable"][0], protocol)
    values = {
        "state_index": 1,
        "sim_time_s": 0.001,
        "position_enu_m": (0, 0, 2),
        "velocity_enu_mps": (0, 0, 0),
        "attitude_wxyz": (1, 0, 0, 0),
        "angular_velocity_flu_radps": (0, 0, 0),
        "observation_source": "ESTIMATED",
        "world_json": mission.world_json,
        "world_sha256": mission.world_sha256,
    }
    assert PoseSample(**values).world_sha256 == mission.world_sha256
    with pytest.raises(ValueError, match="hash mismatch"):
        PoseSample(**{**values, "world_json": mission.world_json.replace("tower", "changed")})
    with pytest.raises(ValueError, match="hash mismatch"):
        PoseSample(**{**values, "world_json": ""})
