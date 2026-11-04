"""Sensor visibility, no hidden-map interface, and volumetric certificate risks."""

import copy
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from core.state import QuadState
from navigation.beam_volume import clipped_minimum_radius
from navigation.depth import FiniteFovDepthSensor
from navigation.observed_map import ObservedMap
from navigation.online import NavigationRejected, ObservedNavigator
from navigation.unknown import configuration, navigator_settings
from navigation.world import World
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks


def capture(case, position=None, duration=0.3):
    protocol = configuration()
    world = World(case, protocol)
    sensor = FiniteFovDepthSensor(world, protocol["sensor"])
    state = QuadState(
        position_world_m=np.array(position or case["start_m"]),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=np.zeros(3),
    )
    frames = []
    audits = []
    held_input = object()

    def observe(step, committed, held):
        frames.append(sensor.sample(step, committed))
        audits.append(copy.deepcopy(sensor.latest_audit))

    list(
        SimulationRunner(integrator=RungeKutta4Integrator()).iter_steps(
            spec=SimulationSpec(
                dt_physics_s=0.001, dt_sensor_s=0.05, dt_control_s=0.01, duration_s=duration
            ),
            initial_state=state.as_vector(),
            initial_plant_input=held_input,
            hooks=SchedulerHooks(
                on_sensor_context=observe,
                on_dynamics=lambda step, vector, held: np.zeros(13),
                on_plant_input=lambda step, vector, command: held_input,
            ),
        )
    )
    return frames, audits, state


def test_fov_range_and_packet_no_truth_pose():
    case = {
        "id": "visibility",
        "start_m": [0.0, 0.0, 2.5],
        "obstacles": [
            {"id": "behind", "min_enu_m": [-2.1, -0.1, 2.4], "max_enu_m": [-1.9, 0.1, 2.6]},
            {"id": "outside_fov", "min_enu_m": [1.9, 3.9, 2.4], "max_enu_m": [2.1, 4.1, 2.6]},
            {"id": "too_far", "min_enu_m": [4.5, -0.1, 2.4], "max_enu_m": [4.7, 0.1, 2.6]},
        ],
    }
    frames, audits, _ = capture(case)
    assert not {"behind", "outside_fov", "too_far"} & set(audits[0]["first_hit_ids"])
    assert np.max(frames[0].ranges_m) <= 4
    assert (
        not {"position", "attitude", "obstacles", "first_hit_ids", "truth_origin_enu_m"}
        & vars(frames[0]).keys()
    )
    with pytest.raises(ValueError):
        frames[0].ranges_m.setflags(write=True)


def test_occluded_hidden_map_twins_emit_identical_packets():
    protocol = configuration()
    pair = protocol["reachable"][1]
    single = {**copy.deepcopy(pair), "obstacles": pair["obstacles"][:1]}
    frames, audits, state = capture(pair)
    other, _, _ = capture(single)
    assert all("hidden_tower" not in audit["first_hit_ids"] for audit in audits)
    first_map = ObservedMap(navigator_settings(protocol))
    second_map = ObservedMap(navigator_settings(protocol))
    for a, b in zip(frames, other, strict=True):
        assert np.array_equal(a.ranges_m, b.ranges_m)
        assert np.array_equal(a.free_radius_m, b.free_radius_m)
        first_map.update(a, state, "ESTIMATED")
        second_map.update(b, state, "ESTIMATED")
    assert first_map.cells == second_map.cells


def test_hidden_obstacle_is_revealed_after_viewpoint_translation():
    case = configuration()["reachable"][1]
    _, audits, _ = capture(case, [-2.5, -2.0, 2.5])
    assert any("hidden_tower" in audit["first_hit_ids"] for audit in audits)


def test_identical_visible_measurements_give_identical_first_decision():
    protocol = configuration()
    case = protocol["reachable"][1]
    single = {**copy.deepcopy(case), "obstacles": case["obstacles"][:1]}
    first, _, state = capture(case, duration=0.6)
    second, _, _ = capture(single, duration=0.6)
    navigators = []
    for packets in (first, second):
        nav = ObservedNavigator(
            navigator_settings(protocol),
            case["start_m"],
            case["goal_m"],
            "ESTIMATED",
            {"speed_mps": 0.15, "acceleration_mps2": 0.15, "jerk_mps3": 0.3},
        )
        by_step = {p.sample_index: p for p in packets}
        for index in range(60):
            step = SimpleNamespace(step_index=index * 10, time_s=index * 0.01)
            if step.step_index in by_step:
                nav.receive(by_step[step.step_index])
            nav.control(step, state, "ESTIMATED")
        navigators.append(nav)
    a, b = navigators
    assert a.plans == b.plans == 1
    assert a.map.cells == b.map.cells and a.committed_points == b.committed_points
    assert a.remaining_route == b.remaining_route


def test_observed_navigator_never_receives_scenario_geometry():
    protocol = configuration()
    settings = navigator_settings(protocol)
    navigator = ObservedNavigator(
        settings,
        [-3.0, 0.0, 2.5],
        [3.0, 0.0, 2.5],
        "ESTIMATED",
        {"speed_mps": 0.15, "acceleration_mps2": 0.15, "jerk_mps3": 0.3},
    )
    assert not {"reachable", "rejections", "obstacles"} & navigator.protocol.keys()
    assert not any(
        isinstance(value, (World, FiniteFovDepthSensor)) for value in vars(navigator).values()
    )
    assert navigator.map.boxes == () and not navigator.map.cells and not navigator.map.spheres


def test_empty_space_bootstrap_and_whole_capsule_certificate():
    protocol = configuration()
    case = {"id": "empty", "start_m": [-3.0, 0.0, 2.5], "obstacles": []}
    frames, _, state = capture(case)
    observed = ObservedMap(navigator_settings(protocol))
    for packet in frames:
        observed.update(packet, state, "ESTIMATED")
    assert observed.bootstrap(protocol["navigation"])
    admitted, nodes = observed.certify([-3.0, 0.0, 2.5], [-2.0, 0.0, 2.5], 5)
    assert admitted and nodes > 0
    assert not observed.certify([-3.0, 0.0, 2.5], [3.0, 0.0, 2.5], 5)[0]


def test_capsule_through_actual_occluder_is_not_certified():
    protocol = configuration()
    case = protocol["reachable"][0]
    frames, _, state = capture(case)
    observed = ObservedMap(navigator_settings(protocol))
    for packet in frames:
        observed.update(packet, state, "ESTIMATED")
    assert observed.bootstrap(protocol["navigation"])
    assert not observed.certify(case["start_m"], case["goal_m"], 5)[0]


def test_pixel_volume_bound_detects_obstacle_between_center_rays():
    case = {
        "id": "subpixel",
        "start_m": [0.0, 0.0, 2.5],
        "obstacles": [
            {"id": "thin", "min_enu_m": [1.99, -0.01, 2.49], "max_enu_m": [2.01, 0.01, 2.51]}
        ],
    }
    frames, audit, _ = capture(case)
    empty, _, _ = capture({**case, "obstacles": []})
    assert "thin" not in audit[0]["first_hit_ids"]
    assert np.array_equal(frames[0].ranges_m, empty[0].ranges_m)
    assert np.any(frames[0].free_radius_m < empty[0].free_radius_m)


def test_fully_occluded_off_axis_geometry_cannot_change_current_frame():
    # For u in [2/3,sqrt(3)], the geometric x sequence contains a foreground
    # x_i in [1.8/u,2/u]. It intersects every ray reaching hidden y>=2 first.
    foreground = [
        {
            "id": f"cover_{i}",
            "min_enu_m": [1.1 * 1.1**i, 1.8, 0.0],
            "max_enu_m": [1.1 * 1.1**i + 0.01, 3.0, 5.0],
        }
        for i in range(11)
    ]
    base = {"id": "shadow_counterfactual", "start_m": [0.0, 0.0, 2.5], "obstacles": foreground}
    hidden = {
        "id": "hidden_off_axis_tail",
        "min_enu_m": [0.1, 2.0, 2.49],
        "max_enu_m": [3.0, 2.5, 2.51],
    }
    a, _, _ = capture(base)
    b, _, _ = capture({**base, "obstacles": [*foreground, hidden]})
    assert np.array_equal(a[0].ranges_m, b[0].ranges_m)
    assert np.array_equal(a[0].free_radius_m, b[0].free_radius_m)


def test_cone_box_projection_matches_analytic_corner_and_rejects_empty_cone():
    radius = clipped_minimum_radius(
        np.eye(3),
        np.zeros(3),
        [0.1, 2.0, -0.1],
        [3.0, 2.5, 0.1],
        np.array([0.0]),
        np.array([np.sqrt(3)]),
        np.array([-np.sqrt(3)]),
        np.array([np.sqrt(3)]),
    )
    assert radius[0] == pytest.approx(4 / np.sqrt(3) - 1e-6, abs=1e-10)
    radius = clipped_minimum_radius(
        np.eye(3),
        np.zeros(3),
        [2.0, 4.0, -0.1],
        [3.0, 5.0, 0.1],
        np.array([-0.2]),
        np.array([0.2]),
        np.array([-0.2]),
        np.array([0.2]),
    )
    assert np.isinf(radius[0])


@pytest.mark.parametrize(("gap", "expected"), [(0., 0.), (.5e-9, 0.), (1.5e-9, 1.5e-9)])
def test_cone_box_projection_preserves_origin_feasibility_tolerance(gap, expected):
    u0, u1 = np.array([-.2]), np.array([.2])
    radius = clipped_minimum_radius(
        np.eye(3), np.zeros(3), [gap, -1., -1.], [1., 1., 1.], u0, u1, u0, u1, guard_m=0.,
    )
    assert radius.tolist() == [expected]


def test_frontier_moves_away_from_uncertified_shortest_prefix():
    protocol = configuration()
    start = np.array([0.0, 0.0, 2.5])
    case = {
        "id": "unresolved_subpixel",
        "start_m": start.tolist(),
        "obstacles": [
            {"id": "tiny", "min_enu_m": [1.44, -0.01, 2.49], "max_enu_m": [1.46, 0.01, 2.51]}
        ],
    }
    frames, _, state = capture(case)
    nav = ObservedNavigator(
        navigator_settings(protocol),
        start.tolist(),
        [3.0, 0.0, 2.5],
        "ESTIMATED",
        {"speed_mps": 0.15, "acceleration_mps2": 0.15, "jerk_mps3": 0.3},
    )
    for packet in frames:
        nav.map.update(packet, state, "ESTIMATED")
    assert nav.map.bootstrap(protocol["navigation"])
    nav._replan(SimpleNamespace(time_s=0.3), start, state)
    assert nav.plans == 1 and nav.frontier_moves == 1
    target = np.array(nav.committed_points[-1])
    assert target[0] <= start[0] and np.linalg.norm(target-start) > 0


@pytest.mark.parametrize("fault", ["timestamp", "index", "sequence", "source", "pose_source"])
def test_depth_consumer_rejects_bad_provenance_before_map_update(fault):
    protocol = configuration()
    case = protocol["reachable"][0]
    frames, _, state = capture(case)
    nav = ObservedNavigator(
        navigator_settings(protocol),
        case["start_m"],
        case["goal_m"],
        "ESTIMATED",
        {"speed_mps": 0.15, "acceleration_mps2": 0.15, "jerk_mps3": 0.3},
    )
    frame = frames[1]
    if fault == "timestamp":
        frame = replace(frame, timestamp_s=0.04)
    elif fault == "index":
        frame = replace(frame, sample_index=51)
    elif fault == "sequence":
        nav.last_sequence = frame.sequence
    elif fault == "source":
        frame = replace(frame, source="TRUTH_MAP")
    nav.receive(frame)
    with pytest.raises(NavigationRejected):
        nav.control(
            SimpleNamespace(step_index=50, time_s=0.05),
            state,
            "IDEAL_BENCHMARK" if fault == "pose_source" else "ESTIMATED",
        )
    assert not nav.map.cells and nav.frames == 0
