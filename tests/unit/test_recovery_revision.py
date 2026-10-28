"""Certified deceleration suffix, Euclidean coarse search and second-fault handling."""

from types import SimpleNamespace

import numpy as np
import pytest

from navigation.mission import StopSegment
from navigation.observed_map import ObservedMap
from navigation.online import NavigationRejected
from navigation.recovery_holdout import configuration as old_configuration
from navigation.recovery_revision import (
    EuclideanObservedMap,
    RevisedLandingMission,
    certified_stop,
    configuration,
)
from navigation.reference import Segment
from navigation.world import Box


@pytest.mark.parametrize(
    "end", [[1.0, 0.0, 2.5], [0.0, 1.0, 2.5], [-1.0, 0.0, 2.5], [-0.7, -0.7, 2.5]]
)
def test_complete_segment_phase_range_retains_c2_and_admitted_control_hull(end):
    start = np.array([0.0, 0.0, 2.5])
    original = Segment(31.2, 10.45, start, np.array(end), "NAVIGATE")
    for t in np.linspace(original.start_s, original.end_s, 301):
        reference = original.evaluate(t)
        stop, policy = certified_stop(t, 2.0, original, reference, (start, np.array(end)))
        assert stop.inside_certificate(start, np.array(end))
        assert 0 < stop.duration_s <= 2.0
        for field in (
            "position_ref_world_m",
            "velocity_ref_world_mps",
            "acceleration_ref_world_mps2",
        ):
            np.testing.assert_allclose(
                getattr(stop.evaluate(t), field), getattr(reference, field), atol=1e-10
            )
        np.testing.assert_allclose(stop.evaluate(stop.end_s).velocity_ref_world_mps, 0, atol=1e-10)
        np.testing.assert_allclose(
            stop.evaluate(stop.end_s).acceleration_ref_world_mps2, 0, atol=1e-10
        )
        for now in np.linspace(t, stop.end_s, 21):
            value = stop.evaluate(now)
            assert np.linalg.norm(value.velocity_ref_world_mps) <= 0.25
            assert np.linalg.norm(value.acceleration_ref_world_mps2) <= 0.5
            assert stop.jerk(now) <= 1.0
            if policy == "CERTIFIED_ORIGINAL_DECELERATION_TAIL":
                np.testing.assert_allclose(
                    value.position_ref_world_m,
                    original.evaluate(now).position_ref_world_m,
                    atol=1e-12,
                )


def test_recorded_endpoint_overrun_is_resolved_without_enlarging_old_certificate():
    original = Segment(
        31.2, 10.45, np.array([-5.0, -1.0, 2.5]), np.array([-4.0, -1.0, 2.5]), "NAVIGATE"
    )
    ref = original.evaluate(40.11)
    assert not StopSegment.from_reference(40.11, 2.0, ref).inside_certificate(
        original.start_m, original.end_m
    )
    stop, policy = certified_stop(40.11, 2.0, original, ref, (original.start_m, original.end_m))
    assert policy == "CERTIFIED_ORIGINAL_DECELERATION_TAIL"
    assert stop.end_s == original.end_s
    np.testing.assert_allclose(stop.end_m, original.end_m, atol=1e-14)
    with pytest.raises(NavigationRejected):
        certified_stop(40.11, 2.0, original, ref, (original.start_m, original.start_m))


def test_corner_false_positive_is_removed_but_exact_obstruction_and_unknown_space_refuse():
    _, _, p, _, _ = configuration("revision_2_40")
    old, revised = ObservedMap(p), EuclideanObservedMap(p)
    point = np.array([1.0, -5.0, 2.5])
    box = Box("observed-corner", (2.25, -4.25, 0.0), (2.5, -4.0, 6.0))
    old.boxes = revised.boxes = (box,)
    assert not old.line_free(point, point)
    assert revised.line_free(point, point)
    away = point + np.array([-0.5, 0.0, 0.0])
    assert revised.line_free(point, away)
    assert not revised.line_free(point, point + np.array([0.0, 0.5, 0.0]))
    assert not revised.certify(point, away, 7)[0]
    revised.boxes = (Box("actually-blocking", (1.8, -5.1, 0.0), (2.0, -4.9, 6.0)),)
    assert not revised.line_free(point, point)


@pytest.mark.parametrize("phase", ["HOVER", "LAND"])
def test_secondary_failover_preserves_existing_failure_and_reference(phase):
    mission = object.__new__(RevisedLandingMission)
    events = []
    sentinel = object()
    mission.pending_recovery = None
    mission.coordinator = SimpleNamespace(
        failure={"reason": "EXISTING_FAULT", "time_s": 35.0},
        state=phase,
        event=events.append,
        segment=sentinel,
        stable_since_s=36.0,
        settled=0.7,
    )
    event = {"time_s": 37.605, "kind": "position_failover"}
    mission.navigation_recovery_event(event)
    assert mission.coordinator.failure["reason"] == "EXISTING_FAULT"
    assert mission.coordinator.segment is sentinel and mission.coordinator.state == phase
    assert events[0]["reference_action"] == "CONTINUE_EXISTING_CERTIFIED_RECOVERY"
    if phase == "HOVER":
        assert mission.coordinator.stable_since_s is None and mission.coordinator.settled == 0.0
    else:
        assert mission.coordinator.stable_since_s == 36.0
    with pytest.raises(NavigationRejected, match="DUPLICATE"):
        mission.navigation_recovery_event(event)


def test_primary_failover_still_queues_normal_stop_and_terminal_state_rejects():
    mission = object.__new__(RevisedLandingMission)
    mission.pending_recovery = None
    mission.coordinator = SimpleNamespace(failure=None)
    event = {"time_s": 40.105, "kind": "position_failover"}
    mission.navigation_recovery_event(event)
    assert mission.pending_recovery == event
    mission.pending_recovery = None
    mission.coordinator = SimpleNamespace(failure={"reason": "DONE"}, state="FAILED")
    with pytest.raises(NavigationRejected):
        mission.navigation_recovery_event(event)


def test_old_inputs_remain_archived_and_revision_only_changes_declared_contracts():
    _, _, old, _, _ = old_configuration("holdout_1_40")
    spec, _, new, _, _ = configuration("revision_1_40")
    for key in (
        "mission",
        "reference_limit_overrides",
        "sensor",
        "navigation",
        "mapping",
        "planner",
        "body_envelope_radius_m",
        "minimum_surface_clearance_m",
        "tracking_budget_m",
        "braking_reserve_m",
        "guarded_covariance",
    ):
        assert old[key] == new[key]
    assert len(spec["tasks"]) == 12
    for task in spec["tasks"]:
        configuration(task["id"])
    assert old_configuration("holdout_3_40")[3]["start_m"][1] == 1.1
    assert configuration("revision_3_40")[3]["start_m"][1] == 1.0


def test_corrected_obstacle_fixture_allows_takeoff_but_blocks_descent():
    from core.state import QuadState
    from navigation.full_mission import SupportPlaneFilteredDepth
    from navigation.world import World
    from simulation.integrator import RungeKutta4Integrator
    from simulation.runner import SimulationRunner, SimulationSpec
    from simulation.scheduler import SchedulerHooks

    _, _, p, case, _ = configuration("blocked_descent_after_navigation")

    def measured_map(position):
        world = World(case, p)
        sensor = SupportPlaneFilteredDepth(world, p["sensor"], -10.0)
        mapping = EuclideanObservedMap(p)
        state = QuadState(
            np.array(position), np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(3)
        )

        def observe(step, committed, held):
            mapping.update(sensor.sample(step, committed), state, "ESTIMATED")

        list(
            SimulationRunner(integrator=RungeKutta4Integrator()).iter_steps(
                spec=SimulationSpec(
                    dt_physics_s=0.001, dt_sensor_s=0.05, dt_control_s=0.01, duration_s=1.2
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
        return mapping

    start = np.array([-5.0, -1.0, 0.11803867])
    takeoff = measured_map(start)
    assert takeoff.bootstrap(p["navigation"])
    assert takeoff.certify(start, [-5.0, -1.0, 2.5], 7)[0]
    descent = measured_map([-3.0, -1.0, 2.5])
    assert not descent.certify([-3.0, -1.0, 2.5], [-3.0, -1.0, 0.098], 7)[0]
