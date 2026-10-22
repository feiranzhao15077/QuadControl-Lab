"""Forest geometry agreement, observable canopy volume and launch feasibility."""

import hashlib
import json

import numpy as np

from core.state import QuadState
from navigation.forest import SPEC, ForestMission, ForestWorld, configuration
from navigation.full_mission import SupportPlaneFilteredDepth
from navigation.planner import plan_path
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks
from tests.unit.test_mission_safety import ground_views


def test_frozen_geometry_has_one_shared_set_of_tree_solids():
    spec, protocol, case = configuration()
    world = ForestWorld(case, protocol, spec)
    raw, digest = world.payload([case["start_m"], case["goal_m"]])
    scene = json.loads(raw)
    assert hashlib.sha256(raw.encode()).hexdigest() == digest
    assert len(world.boxes) == len(spec["obstacles"]) == 28
    assert scene["forest"]["tree_count"] == 7
    assert scene["forest"]["spec_sha256"] == hashlib.sha256(SPEC.read_bytes()).hexdigest()
    for actual, expected in zip(scene["obstacles"], spec["obstacles"], strict=True):
        assert actual == expected
    assert all(0 <= b.low[2] < b.high[2] <= 6 for b in world.boxes)


def test_single_obstructed_crossing_has_a_wide_feasible_detour_and_clear_pads():
    spec, protocol, case = configuration()
    world = ForestWorld(case, protocol, spec)
    assert not world.line_free(case["start_m"], case["goal_m"])
    path = plan_path(world, case["start_m"], case["goal_m"], protocol["planner"])
    assert len(path["points_enu_m"]) > 2
    for point in (case["start_m"], case["goal_m"]):
        ground = [point[0], point[1], 0.11803867]
        assert world.line_free(ground, point, ground_leg=True)


def test_ground_measurements_certify_the_complete_launch_capsule():
    spec, protocol, case = configuration()
    _, mapping, state = ground_views(spec["obstacles"], (-3, 0, 0.11803867))
    assert mapping.bootstrap(protocol["navigation"])
    assert mapping.certify(state.position_world_m, np.array(case["start_m"]), 5)[0]


def test_canopy_is_an_actual_depth_obstacle_above_the_trunk():
    spec, protocol, case = configuration()
    world = ForestWorld(case, protocol, spec)
    sensor = SupportPlaneFilteredDepth(world, protocol["sensor"], -10.0)
    state = QuadState(
        position_world_m=np.array([-2.0, 0.0, 5.0]),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0, 0, 0]),
        angular_velocity_body_radps=np.zeros(3),
    )
    frames = []
    list(
        SimulationRunner(integrator=RungeKutta4Integrator()).iter_steps(
            spec=SimulationSpec(
                dt_physics_s=0.001, dt_sensor_s=0.05, dt_control_s=0.01, duration_s=0.001
            ),
            initial_state=state.as_vector(),
            initial_plant_input=object(),
            hooks=SchedulerHooks(
                on_sensor_context=lambda step, committed, held: frames.append(
                    sensor.sample(step, committed)
                ),
                on_dynamics=lambda step, vector, held: np.zeros(13),
                on_plant_input=lambda step, vector, command: object(),
            ),
        )
    )
    frame = frames[0]
    hits = {identity for identity in sensor.latest_audit["first_hit_ids"] if "canopy" in identity}
    assert hits and np.any(frame.hit_mask)
    assert (
        not {"truth_origin_enu_m", "first_hit_ids", "forest", "obstacles"} & frame.document().keys()
    )


def test_forest_metadata_and_complete_map_are_absent_from_navigator_interface():
    spec, protocol, case = configuration()
    base = json.loads((SPEC.parent / "phase2_truth_navigation.json").read_text())
    mission = ForestMission(spec, protocol, case, True, base)
    nav = mission.navigator
    assert "forest" in json.loads(mission.world_json)
    assert (
        not {"forest", "trees", "obstacles", "reachable", "forest_spec_sha256"}
        & nav.protocol.keys()
    )
    assert not hasattr(nav, "world") and not hasattr(nav, "depth_sensor")
    assert nav.source == "ESTIMATED"
