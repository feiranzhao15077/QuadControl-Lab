"""Continuous stop bounds, explicit support-plane sensing and terminal guards."""

from types import SimpleNamespace

import numpy as np
import pytest

from core.state import QuadState
from navigation.full_mission import SupportPlaneFilteredDepth, configuration
from navigation.mission import MissionCoordinator, MissionTerminated, StopSegment
from navigation.observed_map import ObservedMap
from navigation.planner import PlanningRejected, plan_path
from navigation.reference import Segment
from navigation.world import World
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks


def test_stop_is_c2_and_curve_stays_inside_admitted_corridor():
    original = Segment(0.0, 12.5, np.zeros(3), np.array([1.0, 0, 0]), "NAVIGATE")
    # Include near-end cases: a smooth stop is permitted only if its entire Bezier
    # hull remains in the already-certified segment; otherwise termination is required.
    admitted = 0
    for t in np.linspace(0, original.end_s, 101):
        r = original.evaluate(t)
        stop = StopSegment.from_reference(t, 2.0, r)
        np.testing.assert_allclose(
            stop.evaluate(t).position_ref_world_m, r.position_ref_world_m, atol=1e-14
        )
        np.testing.assert_allclose(
            stop.evaluate(t).velocity_ref_world_mps, r.velocity_ref_world_mps, atol=1e-14
        )
        np.testing.assert_allclose(
            stop.evaluate(t).acceleration_ref_world_mps2, r.acceleration_ref_world_mps2, atol=1e-14
        )
        np.testing.assert_allclose(stop.evaluate(stop.end_s).velocity_ref_world_mps, 0, atol=1e-14)
        np.testing.assert_allclose(
            stop.evaluate(stop.end_s).acceleration_ref_world_mps2, 0, atol=1e-14
        )
        if stop.inside_certificate(original.start_m, original.end_m):
            admitted += 1
            for moment in np.linspace(t, stop.end_s, 21):
                value = stop.evaluate(moment)
                assert -1e-9 <= value.position_ref_world_m[0] <= 1 + 1e-9
                assert np.linalg.norm(value.velocity_ref_world_mps) <= 0.25
                assert np.linalg.norm(value.acceleration_ref_world_mps2) <= 0.5
                assert stop.jerk(moment) <= 1.0
    assert admitted >= 75
    unsafe = StopSegment.from_reference(0, 2, original.evaluate(4))
    assert not unsafe.inside_certificate(np.zeros(3), np.zeros(3))


def ground_views(obstacles, position=(-3.0, 0, 0.118), mapping=None):
    p = configuration()
    case = {"id": "sensor_certificate", "obstacles": obstacles}
    world = World(case, p)
    sensor = SupportPlaneFilteredDepth(
        world, p["sensor"], p["mission"]["support_plane_extension_min_m"]
    )
    mapping = ObservedMap(p) if mapping is None else mapping
    state = QuadState(
        position_world_m=np.array(position, dtype=float),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0, 0, 0]),
        angular_velocity_body_radps=np.zeros(3),
    )

    def observe(step, committed, held):
        packet = sensor.sample(step, committed)
        assert packet.source == p["sensor"]["source"]
        assert "truth_origin_enu_m" not in packet.document()
        mapping.update(packet, state, "ESTIMATED")

    list(
        SimulationRunner(integrator=RungeKutta4Integrator()).iter_steps(
            spec=SimulationSpec(
                dt_physics_s=0.001, dt_sensor_s=0.05, dt_control_s=0.01, duration_s=0.3
            ),
            initial_state=state.as_vector(),
            initial_plant_input=object(),
            hooks=SchedulerHooks(
                on_sensor_context=observe,
                on_dynamics=lambda step, vector, held: np.zeros(13),
                on_plant_input=lambda step, vector, command: object(),
            ),
        )
    )
    return p, mapping, state


def test_complete_vertical_corridor_uses_measurements_and_retains_overhead_obstacle():
    p, mapping, state = ground_views([])
    assert mapping.bootstrap(p["navigation"])
    target = np.array([-3.0, 0, 2.5])
    assert mapping.certify(state.position_world_m, target, 5)[0]
    _, blocked, state = ground_views(
        [{"id": "overhead", "min_enu_m": [-3.3, -0.3, 1.8], "max_enu_m": [-2.7, 0.3, 2.0]}]
    )
    blocked.bootstrap(p["navigation"])
    assert not blocked.certify(state.position_world_m, target, 5)[0]


def test_support_plane_filter_does_not_remove_floor_touching_obstacles():
    _, mapping, state = ground_views(
        [{"id": "floor_box", "min_enu_m": [-2.6, -0.3, 0], "max_enu_m": [-2.3, 0.3, 0.6]}]
    )
    assert mapping.cells
    assert not mapping.certify(state.position_world_m, np.array([-3.0, 0, 2.5]), 5)[0]


def test_sealed_room_fixture_admits_takeoff_but_not_goal_route():
    p = configuration()
    case = p["no_path_world"]
    _, mapping, state = ground_views(case["obstacles"], (0, 0, 0.118))
    assert mapping.bootstrap(p["navigation"])
    start = np.array(case["start_m"])
    assert mapping.certify(state.position_world_m, start, 5)[0]
    mapping.spheres.append((start.copy(), mapping.radius))
    ground_views(case["obstacles"], case["start_m"], mapping)
    with pytest.raises(PlanningRejected, match="NO_PATH"):
        plan_path(mapping, case["start_m"], case["goal_m"], p["planner"])


def test_terminal_state_cannot_resume_and_bad_lease_cannot_be_accepted():
    p = configuration()
    nav = SimpleNamespace(source="ESTIMATED", plan=SimpleNamespace(time=450, arrivals=[]))
    c = MissionCoordinator(nav, p["mission"], np.zeros(3), 0.1)
    step = SimpleNamespace(time_s=0.0, step_index=0)
    with pytest.raises(MissionTerminated, match="COMMAND_PACKET_REJECTED"):
        c.receive_lease(step, 0, -0.01, "SIMULATED_MISSION_COMMAND_SESSION")
    with pytest.raises(MissionTerminated, match="invalid"):
        c.terminate(step, "invalid")
    assert c.done and c.failure["policy"] == "TERMINATE_BEFORE_NEXT_COMMIT"
    with pytest.raises(RuntimeError, match="Illegal"):
        c.transition("TAKEOFF", 0.01, "restart")
