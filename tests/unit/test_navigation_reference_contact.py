"""Reference feasibility and contact-force invariants at the new integration boundary."""

import numpy as np
import pytest

from core.state import QuadState, quaternion_from_euler_zyx
from navigation.benchmark import configuration
from navigation.ground import CompliantGround
from navigation.reference import ReferencePlan


@pytest.mark.parametrize("axis,sign", [(a, s) for a in range(3) for s in (-1, 1)])
def test_quintic_feedforward_and_analytic_limits(axis, sign):
    protocol, _ = configuration("single_waypoint")
    target = np.zeros(3)
    target[axis] = 2 * sign
    scenario = {"start_on_ground": False, "waypoints_m": [target], "hold_s": 6, "land": False}
    plan = ReferencePlan(scenario, protocol, np.zeros(3))
    segment = plan.segments[1]
    for t in np.linspace(segment.start_s, segment.end_s, 501):
        ref = segment.evaluate(t)
        assert np.linalg.norm(ref.velocity_ref_world_mps) <= 0.25 + 1e-12
        assert np.linalg.norm(ref.acceleration_ref_world_mps2) <= 0.15 + 1e-12
    for t in (segment.start_s, segment.end_s):
        ref = segment.evaluate(t)
        assert np.linalg.norm(ref.velocity_ref_world_mps) < 1e-12
        assert np.linalg.norm(ref.acceleration_ref_world_mps2) < 1e-12
    t = segment.start_s + 0.4 * segment.duration_s
    h = 1e-4
    before, after = segment.evaluate(t - h), segment.evaluate(t + h)
    middle = segment.evaluate(t)
    assert np.allclose(
        (after.position_ref_world_m - before.position_ref_world_m) / (2 * h),
        middle.velocity_ref_world_mps,
        atol=1e-8,
    )
    assert np.allclose(
        (after.velocity_ref_world_mps - before.velocity_ref_world_mps) / (2 * h),
        middle.acceleration_ref_world_mps2,
        atol=1e-8,
    )


def state(z, *, roll=0, velocity=(0, 0, 0)):
    return QuadState(
        position_world_m=np.array([0.0, 0.0, z]),
        velocity_world_mps=np.array(velocity, dtype=float),
        attitude_wb=quaternion_from_euler_zyx(roll, 0, 0),
        angular_velocity_body_radps=np.zeros(3),
    )


def test_ground_is_unilateral_pure_restoring_and_dissipative():
    protocol, _ = configuration("hover_offset")
    ground = CompliantGround(protocol["ground"], 1.0)
    airborne = ground.forces(state=state(1.0), time_s=0.0)
    assert airborne.is_zero
    preload = 9.80665 / protocol["ground"]["total_stiffness_Npm"]
    resting = state(0.12 - preload)
    original = resting.as_vector().copy()
    first = ground.forces(state=resting, time_s=0.0)
    second = ground.forces(state=resting, time_s=0.0)
    assert first.force_world_N[2] == pytest.approx(9.80665)
    assert np.array_equal(first.force_world_N, second.force_world_N)
    assert np.array_equal(resting.as_vector(), original)
    assert np.linalg.norm(first.torque_body_Nm) < 1e-12
    tilted = ground.forces(state=state(0.12, roll=0.04), time_s=0.0)
    assert tilted.torque_body_Nm[0] < 0
    sliding = ground.forces(state=state(0.119, velocity=(0.2, 0, 0)), time_s=0.0)
    assert sliding.force_world_N[0] < 0
    releasing = ground.forces(state=state(0.119, velocity=(0, 0, 5)), time_s=0.0)
    assert releasing.force_world_N[2] >= 0
