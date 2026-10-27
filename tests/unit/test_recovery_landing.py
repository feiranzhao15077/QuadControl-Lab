"""Measured landing admission, blocked corridors and emergency-state guards."""

import copy
from types import SimpleNamespace

import numpy as np
import pytest

from core.state import QuadState
from navigation.full_mission import SupportPlaneFilteredDepth
from navigation.mission import MissionTerminated
from navigation.observed_map import ObservedMap
from navigation.online import NavigationRejected, OnlineReference
from navigation.recovery_development import configuration as recovery_configuration
from navigation.recovery_landing import LandingAudit, RecoveryLandingCoordinator, fresh_stable_scan
from navigation.reference import Segment
from navigation.world import World
from simulation.integrator import RungeKutta4Integrator
from simulation.runner import SimulationRunner, SimulationSpec
from simulation.scheduler import SchedulerHooks


def scan_views(timestamp=5.0):
    return [
        SimpleNamespace(
            packet=SimpleNamespace(
                sequence=i, timestamp_s=timestamp, view_index=i % 6, scan_roll_rad=float(i // 6)
            )
        )
        for i in range(24)
    ]


def test_full_scan_requires_all_unique_current_post_settling_views():
    mapping = SimpleNamespace(evidence_views=scan_views())
    assert len(fresh_stable_scan(mapping, 5.0, 4.0, 1.25, 24)) == 24
    assert fresh_stable_scan(mapping, 5.0, None, 1.25, 24) is None
    assert fresh_stable_scan(mapping, 6.3, 4.0, 1.25, 24) is None
    assert fresh_stable_scan(mapping, 5.0, 5.01, 1.25, 24) is None
    mapping.evidence_views[-1] = mapping.evidence_views[0]
    assert fresh_stable_scan(mapping, 5.0, 4.0, 1.25, 24) is None


@pytest.mark.parametrize("blocked", [False, True])
def test_sensor_only_full_vertical_volume_distinguishes_floor_obstacle(blocked):
    _, _, protocol, base_case = recovery_configuration("backup_stop_seed1")
    case = copy.deepcopy(base_case)
    if blocked:
        case["obstacles"].append(
            {
                "id": "emergency-landing-probe-box",
                "min_enu_m": [-3.8, -1.45, 0.0],
                "max_enu_m": [-3.2, -0.85, 0.55],
            }
        )
    world = World(case, protocol)
    sensor = SupportPlaneFilteredDepth(
        world, protocol["sensor"], protocol["mission"]["support_plane_extension_min_m"]
    )
    mapping = ObservedMap(protocol)
    start = np.array([-3.5, -1.1333537962036733, 2.5])
    state = QuadState(start, np.zeros(3), np.array([1.0, 0, 0, 0]), np.zeros(3))

    def observe(step, committed, held):
        del held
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
    assert len(mapping.scan_views) == 24 and mapping.bootstrap(protocol["navigation"])
    target = start.copy()
    target[2] = 0.098
    accepted, _ = mapping.certify(
        start, target, protocol["navigation"]["certificate_subdivision_depth"]
    )
    assert accepted is not blocked


def coordinator(*, certificate=True, stale=False):
    _, _, protocol, _ = recovery_configuration("backup_stop_seed1")
    start = np.array([-3.5, -1.13, 2.5])
    limits = {"speed_mps": 0.18, "acceleration_mps2": 0.15, "jerk_mps3": 0.3}
    plan = OnlineReference(
        start, start, {"maximum_duration_s": 450.0, "minimum_hold_s": 3.0}, limits
    )
    mapping = SimpleNamespace(evidence_views=scan_views(), certify=lambda *args: (certificate, 3))

    def ingest(*args):
        if stale:
            raise NavigationRejected("DEPTH_STALE_OR_MISSING")

    nav = SimpleNamespace(
        source="ESTIMATED",
        plan=plan,
        map=mapping,
        ingest=ingest,
        settings={"settled_error_m": 0.03, "certificate_subdivision_depth": 7},
        protocol={"planner": {"timeout_s": 2.0}},
    )
    emergency = {"required_view_count": 24, "maximum_scan_age_s": 1.25, "scan_deadline_s": 12.0}
    c = RecoveryLandingCoordinator(
        nav, protocol["mission"], start, 0.098, emergency_settings=emergency
    )
    c.state = "HOVER"
    c.failure = {"time_s": 0.0, "reason": "PRIMARY_POSITION_TIMEOUT_BACKUP_STOP"}
    c.segment = Segment(0.0, 2.0, start, start, "NAVIGATE")
    c.hold = Segment(2.0, 450.0, start, start, "HOVER")
    c.last_lease = 5.0
    c.settled = 0.5
    c.stable_since_s = 4.0
    state = QuadState(start, np.zeros(3), np.array([1.0, 0, 0, 0]), np.zeros(3))
    return c, state


def test_certified_scan_enters_land_then_preserves_failed_mission():
    c, state = coordinator()
    step = SimpleNamespace(time_s=5.0, step_index=5000)
    c.control(step, state, "ESTIMATED")
    assert c.state == "LAND"
    assert c.failure["policy"] == "CERTIFIED_STOP_SCAN_LAND_THEN_FAILED"
    assert c.corridors[-1]["phase"] == "EMERGENCY_LAND" and c.corridors[-1]["accepted"]
    c.landed(SimpleNamespace(time_s=35.0, step_index=35000))
    assert c.state == "FAILED" and c.failure["landing_finished_at_s"] == 35.0


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("blocked", "EMERGENCY_LAND_CORRIDOR_UNCERTIFIED"),
        ("stale", "DEPTH_STALE_OR_MISSING"),
    ],
)
def test_blocked_or_stale_depth_refuses_without_land_transition(fault, reason):
    c, state = coordinator(certificate=fault != "blocked", stale=fault == "stale")
    with pytest.raises(MissionTerminated, match=reason):
        c.control(SimpleNamespace(time_s=5.0, step_index=5000), state, "ESTIMATED")
    assert c.state == "FAILED" and c.failure["terminal_reason"] == reason
    assert all(item["to"] != "LAND" for item in c.transitions)


def test_braking_audit_stops_accumulating_when_descent_begins():
    _, _, protocol, case = recovery_configuration("backup_stop_seed1")
    audit = LandingAudit(World(case, protocol))
    audit.braking = {
        "brake_start_s": 0.0,
        "stop_speed_mps": 0.02,
        "stop_dwell_s": 0.001,
        "maximum_distance_m": 0.5,
        "stop_deadline_from_brake_s": 5.0,
    }
    state = QuadState(
        np.array([-5.0, 0.0, 2.5]), np.zeros(3), np.array([1.0, 0, 0, 0]), np.zeros(3)
    )
    audit.start = state.position_world_m.copy()
    audit.stages = [np.zeros(3) for _ in range(4)]
    audit.committed(0, state.as_vector(), 0.001)
    assert audit.stopped_at == 0.001 and audit.brake_distance == 0
    audit.braking_end_s = 0.001
    audit.start = state.position_world_m.copy()
    audit.stages = [np.zeros(3) for _ in range(4)]
    down = state.as_vector().copy()
    down[2] -= 0.2
    audit.committed(1, down, 0.001)
    assert audit.brake_distance == 0 and audit.report()["stop_dwell_completed_at_s"] == 0.001
