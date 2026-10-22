"""Startup continuity, reference delay, validation and immutable legacy composition."""

from types import SimpleNamespace

import numpy as np
import pytest

from navigation.mission import MissionCoordinator
from navigation.online import OnlineReference
from navigation.takeoff import startup_command, startup_duration
from navigation.takeoff_development import configuration

SETTINGS = {"model": "CERTIFIED_QUINTIC_THRUST_V1", "duration_s": 2.0}


@pytest.mark.parametrize("duration", [0, -1, float("nan"), float("inf")])
def test_bad_duration_is_rejected(duration):
    with pytest.raises(ValueError):
        startup_duration({**SETTINGS, "duration_s": duration})


def test_thrust_is_monotonic_with_flat_endpoints_and_no_actuator_state_input():
    t = np.linspace(0, 2, 1001)
    values = [startup_command(SETTINGS, x, 1, 9.80665) for x in t[:-1]]
    thrust = np.array([v.total_thrust_N for v in values] + [9.80665])
    assert thrust[0] == 0 and np.all(np.diff(thrust) >= 0)
    assert np.max(np.diff(thrust) / 0.002) <= 1.875 * 9.80665 / 2
    assert max(thrust[1], 9.80665 - thrust[-2]) < 1e-6
    assert all(np.array_equal(v.attitude_reference.q_ref_wb, [1, 0, 0, 0]) for v in values)
    assert startup_command(SETTINGS, 2, 1, 9.80665) is None
    assert startup_command(None, 0, 1, 9.80665) is None
    with pytest.raises(ValueError):
        startup_command(SETTINGS, -0.01, 1, 9.80665)


@pytest.mark.parametrize("enabled", [False, True])
def test_ground_hold_then_original_climb_and_no_landing_delay(enabled):
    start, target = np.array([0.0, 0, 0.118]), np.array([0.0, 0, 1.5])
    plan = OnlineReference(
        start,
        target,
        {"maximum_duration_s": 450, "minimum_hold_s": 1},
        {"speed_mps": 0.15, "acceleration_mps2": 0.5, "jerk_mps3": 1},
    )
    nav = SimpleNamespace(source="ESTIMATED", plan=plan)
    settings = {"takeoff_startup": SETTINGS} if enabled else {}
    c = MissionCoordinator(nav, settings, start, 0.1)
    events = []
    c.event = events.append
    c._move(SimpleNamespace(time_s=2.65), target, "TAKEOFF")
    climb = 4.65 if enabled else 2.65
    assert c.segment.start_s == climb
    for t in np.linspace(2.65, climb, 5):
        _, ref = c.reference.at(t)
        np.testing.assert_array_equal(ref.position_ref_world_m, start)
        np.testing.assert_array_equal(ref.velocity_ref_world_mps, [0, 0, 0])
        np.testing.assert_array_equal(ref.acceleration_ref_world_mps2, [0, 0, 0])
    assert len([e for e in events if e["kind"] == "takeoff_startup"]) == int(enabled)
    c.state = "HOVER"
    c._move(SimpleNamespace(time_s=25), start, "LAND")
    assert c.segment.start_s == 25


def test_new_composition_changes_only_declared_startup_and_task_metadata():
    from navigation.bootstrap_development import configuration as old_configuration

    spec, _, p, _ = configuration("start_observed_medium")
    _, _, old, _ = old_configuration("boot_observed_medium")
    assert p["mission"].pop("takeoff_startup") == spec["takeoff_startup"]
    p.pop("takeoff_development_protocol_sha256")
    p["noise_development_task"] = old["noise_development_task"]
    assert p == old


def test_collective_startup_is_allocatable_at_zero_and_tiny_thrust():
    from core.mixer import AllocationResult, Wrench, allocate
    from core.params import load_params
    from navigation.forest import ROOT

    params = load_params(ROOT / "configs/quad_params.yaml")
    settings = {**SETTINGS, "model": "CERTIFIED_COLLECTIVE_SPOOLUP_V2"}
    for t in [0, 1e-8, 0.01, 0.05, 1, 1.99]:
        command = startup_command(settings, t, params.body.mass_kg, params.environment.gravity_mps2)
        result = allocate(
            requested_wrench=Wrench(
                total_thrust_N=command.total_thrust_N, torque_body_Nm=np.zeros(3)
            ),
            params=params,
        )
        assert isinstance(result, AllocationResult) and result.alpha == 1
        assert np.all(result.rotor_speed_squared_radps2 >= 0)
        assert np.ptp(result.rotor_speed_squared_radps2) < 1e-9
