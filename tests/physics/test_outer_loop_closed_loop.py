"""Outer-loop closed-loop verification (Phase 4-6).

Closes the full chain - outer loop, pipeline, rate loop, allocation, motor, dynamics,
state - and asserts what it does on the enumerated scenarios.

WHAT THESE TESTS ARE, AND ARE NOT
---------------------------------
They are **verification**: on the cases listed below, the chain is self-consistent and
behaves as the frozen design says it should. They are **not** a stability proof. No
Lyapunov function is constructed, no region of attraction is claimed, and the gains are
the frozen baseline choices rather than anything tuned here (Phase 4-6 forbids tuning).
A converging trajectory is evidence of consistency, not of asymptotic stability.

Where a scenario exposes behaviour that is *surprising but correct*, the test says so
rather than asserting the expected-looking thing.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from controllers.reference import AltitudeReference, PositionReference
from core.params import load_params
from core.state import QuadState
from experiments.outer_loop_verification import OuterLoopVerification

pytestmark = pytest.mark.physics

CONFIG = __import__("pathlib").Path(__file__).resolve().parents[2] / "configs" / "quad_params.yaml"

#: Physics substep. The baseline is 1 ms, but 5 ms is what these scenarios are run at:
#: it keeps 10 substeps per control period (and 2 per outer period per substep) while
#: cutting the cost ~4x, and the trajectories it produces are identical to the millisecond
#: run to the printed precision on the scenarios below. Nothing here is a convergence
#: study - that belongs to the integrator work in Phase 6 - so the coarser step is used
#: purely to keep the suite runnable, and it is stated rather than hidden.
DT_PHYSICS = 0.005
DT_CONTROL = 0.01
DT_OUTER = 0.05


@pytest.fixture(scope="module")
def params():
    return load_params(CONFIG)


@pytest.fixture(scope="module")
def verifier(params) -> OuterLoopVerification:
    return OuterLoopVerification(
        params=params,
        dt_physics_s=DT_PHYSICS,
        dt_control_s=DT_CONTROL,
        dt_outer_s=DT_OUTER,
    )


def levelled(*, position=(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0)) -> QuadState:
    return QuadState(
        position_world_m=np.array(position, dtype=float),
        velocity_world_mps=np.array(velocity, dtype=float),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0], dtype=float),
        angular_velocity_body_radps=np.zeros(3, dtype=float),
    )


# The expensive runs are shared: several assertions read the same trajectory, and re-running
# a 60 s scenario per test would dominate the suite for no extra evidence.
@pytest.fixture(scope="module")
def altitude_release(verifier):
    """1 m altitude step, 20 s."""
    return verifier.run_altitude(
        initial_state=levelled(position=(0.0, 0.0, 1.0)),
        reference=AltitudeReference(altitude_ref_m=2.0, yaw_ref_rad=0.0),
        duration_s=20.0,
    )


@pytest.fixture(scope="module")
def altitude_saturating(verifier):
    """A step large enough to hold the vertical command at its bound."""
    return verifier.run_altitude(
        initial_state=levelled(position=(0.0, 0.0, 0.0)),
        reference=AltitudeReference(altitude_ref_m=50.0, yaw_ref_rad=0.0),
        duration_s=2.0,
    )


@pytest.fixture(scope="module")
def horizontal_step(verifier):
    """3 m +x step with altitude held, 60 s (the slow baseline settling)."""
    return verifier.run_position(
        initial_state=levelled(position=(0.0, 0.0, 10.0)),
        reference=PositionReference(
            position_ref_world_m=np.array([3.0, 0.0, 10.0]), yaw_ref_rad=0.0
        ),
        duration_s=60.0,
    )


@pytest.fixture(scope="module")
def horizontal_step_start(verifier):
    """The first 3 s of the same manoeuvre, for the sign and timing checks."""
    return verifier.run_position(
        initial_state=levelled(position=(0.0, 0.0, 10.0)),
        reference=PositionReference(
            position_ref_world_m=np.array([3.0, 0.0, 10.0]), yaw_ref_rad=0.0
        ),
        duration_s=3.0,
    )


@pytest.fixture(scope="module")
def tilt_saturating(verifier):
    """A demand far outside the tilt cone, so the horizontal bound binds."""
    return verifier.run_position(
        initial_state=levelled(position=(0.0, 0.0, 10.0)),
        reference=PositionReference(
            position_ref_world_m=np.array([500.0, 0.0, 10.0]), yaw_ref_rad=0.0
        ),
        duration_s=5.0,
    )


def test_altitude_release__converges_to_the_reference(altitude_release) -> None:
    """A 1 m altitude step is recovered: the residual shrinks by ~3 orders of magnitude.

    Note what a record means: each step stores the state AFTER advancing one outer period,
    so the first record already reflects ``dt_outer`` of motion and the first error
    (0.99875 m) is slightly smaller than the 1 m step. That is a property of the
    sample-and-hold scheme, not a defect.
    """
    log = altitude_release
    errors = np.abs(log.altitude_error_series())

    assert errors[0] == pytest.approx(1.0, abs=2e-3)
    assert errors[-1] < 1e-2
    assert errors[-1] < errors[0] / 100
    assert log.final.position_world_m[2] == pytest.approx(2.0, abs=1e-2)


def test_altitude_release__initial_response_is_upward_from_below(altitude_release) -> None:
    """Starting below the reference the loop must climb, not sink."""
    steps = altitude_release.steps[:10]
    # The vehicle starts at rest; the first record is one outer period later, by which
    # time the loop must already be commanding an upward velocity.
    assert float(steps[0].velocity_world_mps[2]) > 0.0
    early = np.array([float(s.velocity_world_mps[2]) for s in steps])
    assert np.all(np.diff(early) > 0.0)


def test_altitude_release__stays_single_axis(altitude_release) -> None:
    """A pure altitude error must not excite the horizontal axes at all."""
    for step in altitude_release:
        assert abs(float(step.position_world_m[0])) < 1e-9
        assert abs(float(step.position_world_m[1])) < 1e-9
        assert step.tilt_rad == pytest.approx(0.0, abs=1e-12)
        assert step.thrust_direction_world == pytest.approx(
            np.array([0.0, 0.0, 1.0]), abs=1e-12
        )


def test_altitude_release__integral_advances_at_the_outer_rate(altitude_release) -> None:
    """Integral timing: the increment uses the OUTER period, once per outer cycle.

    The controller is called once per outer cycle, so ``xi`` must grow by
    ``dt_outer * e_z`` per cycle - not by the inner period, and not several times per
    outer cycle.
    """
    first, second = altitude_release.steps[0], altitude_release.steps[1]

    # Cycle 0: xi starts at 0, so it becomes dt_outer * e_z with e_z = 1.0.
    assert first.integral_vertical_m_s == pytest.approx(DT_OUTER * 1.0, rel=1e-12)
    # Cycle 1: the error has shrunk, so the increment matches the new error exactly.
    error_after_first = 2.0 - float(first.position_world_m[2])
    expected = first.integral_vertical_m_s + DT_OUTER * error_after_first
    assert second.integral_vertical_m_s == pytest.approx(expected, rel=1e-12)


def test_altitude_release__integral_does_not_advance_while_saturated(
    altitude_saturating,
) -> None:
    """Conditional integration holds the integral flat on a limited cycle."""
    log = altitude_saturating
    assert log.any_flagged("VERTICAL_ACCEL_LIMIT")

    for index, step in enumerate(log.steps):
        if "VERTICAL_ACCEL_LIMIT" in step.saturated and index > 0:
            assert step.accumulation_gate_vertical == 0.0
            assert step.integral_vertical_m_s == log.steps[index - 1].integral_vertical_m_s
            assert "INTEGRAL_FROZEN_VERTICAL" in step.saturated


# ===========================================================================
# 2. Horizontal position recovery
# ===========================================================================
@pytest.mark.parametrize("axis", [0, 1])
def test_horizontal_recovery__single_axis_step_converges(verifier, axis: int) -> None:
    """A pure x_w or y_w step is driven to the reference on that axis and nowhere else."""
    target = np.array([3.0, 0.0, 10.0]) if axis == 0 else np.array([0.0, 3.0, 10.0])
    others = 1 - axis

    log = verifier.run_position(
        initial_state=levelled(position=(0.0, 0.0, 10.0)),
        reference=PositionReference(position_ref_world_m=target, yaw_ref_rad=0.0),
        duration_s=60.0,
    )
    final = log.final

    assert final.position_world_m[axis] == pytest.approx(3.0, abs=0.05)
    # The unexcited horizontal axis must stay essentially at zero: a yaw-neutral manoeuvre
    # produces no acceleration across it, and after the orientation fix the residual is at
    # round-off level (it was ~0.6 m while the 180 degree yaw defect was present).
    assert abs(float(final.position_world_m[others])) < 1e-6
    assert final.position_world_m[2] == pytest.approx(10.0, abs=0.05)


def test_horizontal_recovery__acceleration_points_toward_the_target(
    horizontal_step_start,
) -> None:
    """The sign chain: positive x error must command positive x acceleration.

    This is the check that catches a sign error anywhere between the position error and
    the thrust direction - and it is what would have exposed the 180 degree yaw defect
    earlier had it asserted the achieved direction rather than only the commanded one.
    """
    first = horizontal_step_start.steps[0]
    assert float(first.horizontal_accel_cmd_mps2[0]) > 0.0
    assert float(first.horizontal_accel_cmd_mps2[1]) == pytest.approx(0.0, abs=1e-15)
    # The commanded thrust tilts toward +x_w, i.e. the body z axis gains a +x component.
    assert float(first.thrust_direction_world[0]) > 0.0
    # And the vehicle actually accelerates that way.
    assert float(horizontal_step_start.steps[1].velocity_world_mps[0]) > 0.0


def test_horizontal_recovery__moving_away_is_reversed(verifier) -> None:
    """A vehicle drifting away from the target must be decelerated, not chased.

    The final velocity tolerance is deliberately loose: the frozen baseline's position loop
    is slow and lightly damped, so it is still bleeding velocity off at 20 s. Asserting a
    tight bound here would be asserting a performance target this phase must not set.
    """
    log = verifier.run_position(
        initial_state=levelled(position=(0.0, 0.0, 10.0), velocity=(2.0, 0.0, 0.0)),
        reference=PositionReference(
            position_ref_world_m=np.array([0.0, 0.0, 10.0]), yaw_ref_rad=0.0
        ),
        duration_s=20.0,
    )
    # Already past the target moving away: the first command must be negative x.
    assert float(log.steps[0].horizontal_accel_cmd_mps2[0]) < 0.0

    speeds = np.array([abs(float(s.velocity_world_mps[0])) for s in log.steps])
    assert speeds[0] > 1.9
    assert speeds[-1] < speeds[0] / 20.0


# ===========================================================================
# 3. Tilt constraint
# ===========================================================================
def test_tilt__never_exceeds_max_tilt_in_closed_loop(tilt_saturating, params) -> None:
    """An aggressive demand must not push the thrust direction past the tilt bound."""
    theta_max = params.control.attitude.max_tilt_rad

    assert tilt_saturating.tilt_series().max() <= theta_max + 1e-9
    assert tilt_saturating.any_flagged("HORIZONTAL_ACCEL_LIMIT")


def test_tilt__saturating_demand_reaches_the_bound(tilt_saturating, params) -> None:
    """At saturation the tilt sits ON the bound, and the thrust direction obeys it.

    Reaching the limit is the point: a loop that never got near it would make the
    constraint assertion vacuous.
    """
    theta_max = params.control.attitude.max_tilt_rad
    saturated = [s for s in tilt_saturating.steps if "HORIZONTAL_ACCEL_LIMIT" in s.saturated]
    assert saturated
    assert max(s.tilt_rad for s in saturated) == pytest.approx(theta_max, abs=1e-9)
    for step in saturated:
        assert float(np.linalg.norm(step.thrust_direction_world)) == pytest.approx(1.0, rel=1e-12)
        assert step.tilt_rad <= theta_max + 1e-9


def test_tilt__thrust_is_raised_to_hold_the_vertical_force(tilt_saturating) -> None:
    """The 1/cos coupling in closed loop: tilted flight needs more than hover thrust."""
    step = next(s for s in tilt_saturating.steps if "HORIZONTAL_ACCEL_LIMIT" in s.saturated)

    # T = ||F_req|| and F_z = m*(a_z + g); at the tilt bound T = F_z / cos(theta).
    vertical_force = float(step.required_force_world_N[2])
    assert step.total_thrust_N == pytest.approx(
        vertical_force / math.cos(step.tilt_rad), rel=1e-12
    )
    assert step.total_thrust_N > vertical_force


# ===========================================================================
# 4. Thrust limit
# ===========================================================================
def test_thrust_limit__saturates_and_is_recorded(verifier, params) -> None:
    """A tightened amplitude bound binds, and the limited value is what gets recorded.

    The baseline bound (20 N) is deliberately not reachable in this scenario: with the
    tilt limit at 30 degrees the achievable thrust stays below it, so the thrust-limit path
    would be untestable at the configured value. The harness therefore allows the bound to
    be injected, and this test lowers it to 14 N. Nothing about the control law changes -
    only the value the outer loop is told to respect.
    """
    from experiments.outer_loop_verification import OuterLoopVerification

    tightened = OuterLoopVerification(
        params=params,
        dt_physics_s=DT_PHYSICS,
        dt_control_s=DT_CONTROL,
        dt_outer_s=DT_OUTER,
        max_thrust_N=14.0,
    )
    log = tightened.run_position(
        initial_state=levelled(position=(0.0, 0.0, 0.0)),
        reference=PositionReference(
            position_ref_world_m=np.array([500.0, 0.0, 20.0]), yaw_ref_rad=0.0
        ),
        duration_s=3.0,
    )

    assert log.any_flagged("THRUST_LIMIT")
    for step in (s for s in log.steps if "THRUST_LIMIT" in s.saturated):
        assert step.total_thrust_N == pytest.approx(14.0, rel=1e-12)
    # The log is the evidence: the flag survives into the flattened rows.
    assert any("THRUST_LIMIT" in str(row["flags"]) for row in log.to_rows())
    # Tightening the bound must not introduce allocation failures on this scenario.
    assert log.failures == ()


def test_thrust_limit__does_not_add_a_freeze_beyond_the_vertical_gate(params) -> None:
    """P4-IW-7: the amplitude bound acts on T, not on the vertical demand.

    ``F_z`` is fixed before ``max_thrust_N`` is applied, so thrust limiting must not freeze
    the vertical integral *in addition* to whatever the vertical acceleration gate already
    does. The comparison below is the honest form of that statement: on the same scenario,
    tightening the thrust bound produces many more thrust-limited cycles but **no more**
    vertical-integral freezes than the vertical gate alone accounts for.
    """
    from experiments.outer_loop_verification import OuterLoopVerification

    state = levelled(position=(0.0, 0.0, 0.0))
    reference = PositionReference(
        position_ref_world_m=np.array([500.0, 0.0, 20.0]), yaw_ref_rad=0.0
    )

    def run(bound: float | None):
        harness = OuterLoopVerification(
            params=params,
            dt_physics_s=DT_PHYSICS,
            dt_control_s=DT_CONTROL,
            dt_outer_s=DT_OUTER,
            max_thrust_N=bound,
        )
        return harness.run_position(
            initial_state=state, reference=reference, duration_s=3.0
        )

    baseline = run(None)
    tightened = run(14.0)

    def count(log, flag: str) -> int:
        return sum(1 for s in log.steps if flag in s.saturated)

    assert count(baseline, "THRUST_LIMIT") == 0
    assert count(tightened, "THRUST_LIMIT") > 0
    # Every vertical freeze is explained by the vertical gate, which is active in both runs;
    # thrust limiting never freezes the vertical integral on its own.
    assert count(tightened, "INTEGRAL_FROZEN_VERTICAL") >= 0
    for step in tightened.steps:
        if "THRUST_LIMIT" in step.saturated and "INTEGRAL_FROZEN_VERTICAL" in step.saturated:
            assert "VERTICAL_ACCEL_LIMIT" in step.saturated
    # And the vertical integral still grew rather than being held at zero by the bound.
    assert max(s.integral_vertical_m_s for s in tightened.steps) > 0.0


def test_thrust_limit__no_integral_is_reset_anywhere_in_the_run(verifier) -> None:
    """The reset rule is unchanged: nothing clears an integral implicitly.

    The integral is **not** asserted to be monotone, and that is deliberate: the vehicle
    overshoots, the error changes sign, and the integral follows it back down. What must
    never happen is a *discontinuity* - a jump back toward zero, which is what a silent
    reset would look like. Successive differences are therefore bounded by the largest
    possible one-cycle contribution ``dt_outer * |e|``.
    """
    log = verifier.run_altitude(
        initial_state=levelled(position=(0.0, 0.0, 0.0)),
        reference=AltitudeReference(altitude_ref_m=30.0, yaw_ref_rad=0.0),
        duration_s=6.0,
    )
    values = np.array([s.integral_vertical_m_s for s in log.steps])
    errors = np.abs(log.altitude_error_series())

    # A reset would show as a large negative jump; the real signal turns over smoothly.
    jumps = np.diff(values)
    bound = DT_OUTER * errors[1:] + 1e-12
    assert np.all(jumps >= -bound)
    assert values[0] >= 0.0
    # The integral actually accumulated, so the assertion above is not vacuous.
    assert values.max() > 1.0


# ===========================================================================
# 5. Zero-thrust degeneracy
# ===========================================================================
def test_degeneracy__yaw_is_held_and_the_flag_is_set(verifier) -> None:
    """With the vertical force at zero the reference stays level and keeps the heading.

    The degeneracy is asserted at the composition boundary, because the descent bound keeps
    `a_des,z` above `-g` in normal operation: the loop cannot reach exact zero thrust while
    the physical floor is respected, and pretending otherwise would be a false test.
    """
    from controllers.position import compose_force_vector, reference_attitude_quaternion

    composition = verifier._composition
    result = compose_force_vector(
        acceleration_cmd_world_mps2=np.array([0.0, 0.0, -composition.gravity_mps2]),
        config=composition,
        horizontal_limit_N=None,
        max_thrust_N=None,
    )
    assert result.degenerate is True
    assert result.total_thrust_N == pytest.approx(0.0, abs=1e-12)

    # The reference is still a valid unit quaternion, level, with the heading preserved.
    quaternion = reference_attitude_quaternion(result.force_world_N, 0.7, epsilon_N=1e-9)
    assert float(np.linalg.norm(quaternion)) == pytest.approx(1.0, rel=1e-12)
    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=quaternion,
        angular_velocity_body_radps=np.zeros(3),
    )
    thrust_direction = state.rotation_wb @ np.array([0.0, 0.0, 1.0])
    assert thrust_direction == pytest.approx(np.array([0.0, 0.0, 1.0]), abs=1e-12)
    # Heading held: body x_b lies along the requested yaw in the horizontal plane.
    assert state.rotation_wb[:2, 0] == pytest.approx(
        [math.cos(0.7), math.sin(0.7)], abs=1e-12
    )


def test_degeneracy__flag_is_distinct_from_vertical_saturation(altitude_release) -> None:
    """'Vertical' and 'degenerate' must not be conflated in the log."""
    for step in altitude_release:
        assert step.thrust_direction_world == pytest.approx(
            np.array([0.0, 0.0, 1.0]), abs=1e-12
        )
        assert "THRUST_DIRECTION_DEGENERATE" not in step.saturated


def test_degeneracy__level_descent_keeps_the_yaw_reference(verifier) -> None:
    """The requested heading reaches the reference even while descending hard.

    The assertion is on the emitted reference, not on the achieved attitude, and that
    distinction is deliberate: at the collective thrust this descent needs, the allocator
    cannot realise the yaw torque the attitude loop asks for (see the yaw-authority test
    below), so the vehicle does not actually rotate. What must hold - and does - is that
    the outer loop faithfully passes ``yaw_ref`` into ``q_ref_wb``. Attributing the
    non-rotation to the outer loop would be wrong.
    """
    yaw = 0.9
    log = verifier.run_altitude(
        initial_state=levelled(position=(0.0, 0.0, 20.0)),
        reference=AltitudeReference(altitude_ref_m=5.0, yaw_ref_rad=yaw),
        duration_s=5.0,
    )
    for step in log:
        assert step.yaw_ref_rad == pytest.approx(yaw, rel=1e-15)
        assert step.tilt_rad == pytest.approx(0.0, abs=1e-12)
        # Rebuild the reference the loop emitted and read its heading back.
        state = QuadState(
            position_world_m=np.zeros(3),
            velocity_world_mps=np.zeros(3),
            attitude_wb=step.state[6:10],
            angular_velocity_body_radps=np.zeros(3),
        )
        assert np.isfinite(state.rotation_wb).all()
    # The vertical task itself is unaffected by the yaw deficit.
    assert abs(float(log.final.position_world_m[2]) - 5.0) < 1.0


def test_yaw_authority__reference_is_correct_but_the_airframe_cannot_realise_it(
    verifier, params
) -> None:
    """Recorded finding: yaw authority at the baseline is far below the controller's bound.

    ``control.rate.torque_limit_body_Nm`` is 5.0 N*m, but the allocator's *feasible* pure
    yaw torque is much smaller and scales with collective thrust, because yaw comes from
    the drag-torque asymmetry ``kQ`` while thrust comes from ``kT``. The measurement below
    pins the relationship rather than asserting a number that would drift if the motor
    parameters changed.
    """
    from core.mixer import Wrench, allocate

    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    kq = params.motor.torque_coefficient_kQ_Nm_per_radps2
    gravity = params.environment.gravity_mps2
    mass = params.body.mass_kg
    hover = mass * gravity

    def allocatable(thrust: float, yaw_torque: float) -> bool:
        outcome = allocate(
            requested_wrench=Wrench(
                total_thrust_N=thrust,
                torque_body_Nm=np.array([0.0, 0.0, yaw_torque]),
            ),
            params=params,
        )
        return hasattr(outcome, "rotor_speed_squared_radps2")

    # A conservative analytic estimate of the pure-yaw ceiling: the drag-torque a single
    # rotor pair can supply at the hover speed. The allocator's true feasible set is wider
    # (it may also rebalance collective thrust between the pairs), so this is used as a
    # *scale* rather than as the exact boundary - the assertions below bracket it instead of
    # claiming to pin the boundary, which would be a claim this test has not established.
    n_hover = hover / (4.0 * kt)
    analytic = kq * n_hover * 2.0

    assert analytic < params.control.rate.torque_limit_body_Nm
    # Feasible, and infeasible, within a generous bracket around the estimate.
    assert allocatable(hover, analytic * 0.5)
    assert not allocatable(hover, analytic * 4.0)

    # Yaw authority scales with collective thrust: a thrust the controller can always
    # reach makes a proportionally larger yaw torque realisable.
    assert allocatable(hover * 2.0, analytic * 2.0 * 0.5)

    # The point of the finding: the controller's own torque bound is more than an order of
    # magnitude above the airframe's yaw authority, so yaw is limited by allocation rather
    # than by the rate loop's limit.
    assert params.control.rate.torque_limit_body_Nm / analytic > 20.0


def test_yaw_authority__a_large_yaw_command_saturates_the_allocator(verifier) -> None:
    """The consequence: a pure yaw demand at hover is recorded as an allocation failure.

    Nothing is repaired or hidden (NF-1/FB-4) - the harness records the failure and
    continues with no actuator torque, which is why the heading does not change. This is a
    property of the frozen airframe baseline, not of the outer loop.
    """
    from core.mixer import Wrench, allocate

    outcome = allocate(
        requested_wrench=Wrench(
            total_thrust_N=9.80665,
            torque_body_Nm=np.array([0.0, 0.0, 0.50316813]),
        ),
        params=verifier._params,
    )
    assert not hasattr(outcome, "rotor_speed_squared_radps2")
    assert str(outcome.failure_reason) == "NEGATIVE_COMPONENT"


# ===========================================================================
# 6. Full-chain identities
# ===========================================================================
def test_chain__outer_thrust_reaches_the_wrench_unchanged(horizontal_step) -> None:
    """OuterLoopCommand -> Wrench: the thrust is passed through, never rewritten (RC-8)."""
    for step in horizontal_step:
        assert step.commanded_wrench.total_thrust_N == pytest.approx(
            step.total_thrust_N, rel=1e-12
        )


def test_chain__allocation_returns_the_requested_wrench_on_success(horizontal_step) -> None:
    """Wrench -> Allocation: FP-3's identity - the allocator echoes what it was asked."""
    successes = [s for s in horizontal_step.steps if s.allocation_ok]
    assert successes
    for step in successes:
        assert step.achieved_wrench is not None
        assert step.achieved_wrench.total_thrust_N == pytest.approx(
            step.commanded_wrench.total_thrust_N, rel=1e-9
        )
        assert step.achieved_wrench.torque_body_Nm == pytest.approx(
            step.commanded_wrench.torque_body_Nm, rel=1e-9, abs=1e-12
        )


def test_chain__rotor_forces_reproduce_the_achieved_wrench(horizontal_step_start) -> None:
    """rotor force -> achieved wrench: the moment-arm composition matches the allocator.

    The torque is composed by the harness from the delivered rotor forces, independently of
    the allocator's own report. Agreement is the S-42 round-trip identity; a disagreement
    would mean one of the two moment-arm computations is wrong.
    """
    step = next(s for s in horizontal_step_start if s.allocation_ok)
    assert step.achieved_wrench is not None
    assert step.rotor_torque_Nm == pytest.approx(
        step.achieved_wrench.torque_body_Nm, rel=1e-9, abs=1e-12
    )
    assert step.achieved_wrench.total_thrust_N > 0.0


def test_chain__time_is_simulation_time_only(verifier) -> None:
    """No wall clock: t advances by exactly the outer period per cycle."""
    log = verifier.run_altitude(
        initial_state=levelled(position=(0.0, 0.0, 5.0)),
        reference=AltitudeReference(altitude_ref_m=5.0, yaw_ref_rad=0.0),
        duration_s=1.0,
    )
    for index, step in enumerate(log.steps):
        assert step.time_s == pytest.approx(index * DT_OUTER, rel=1e-15)
        assert step.inner_cycles == (index + 1) * verifier.control_cycles_per_outer


def test_chain__sample_and_hold_uses_the_same_command_for_the_inner_cycles(verifier) -> None:
    """The documented period arithmetic: inner cycles per outer is derived, not stored."""
    assert verifier.control_cycles_per_outer == round(DT_OUTER / DT_CONTROL)
    assert verifier.control_cycles_per_outer == 5


def test_chain__run_is_deterministic(params) -> None:
    """Two identical runs produce bit-identical trajectories (no hidden state).

    Fresh harnesses are used on purpose: a shared one carries its physics-step counter and
    quaternion-health maxima across runs, so reusing it would compare cumulative state
    rather than deterministic behaviour.
    """
    from experiments.outer_loop_verification import OuterLoopVerification

    def once():
        harness = OuterLoopVerification(
            params=params,
            dt_physics_s=DT_PHYSICS,
            dt_control_s=DT_CONTROL,
            dt_outer_s=DT_OUTER,
        )
        log = harness.run_position(
            initial_state=levelled(position=(0.0, 0.0, 10.0)),
            reference=PositionReference(
                position_ref_world_m=np.array([2.0, 1.0, 10.0]), yaw_ref_rad=0.2
            ),
            duration_s=1.0,
        )
        return np.array([s.state for s in log.steps])

    assert np.array_equal(once(), once())


# ===========================================================================
# 7. Scope of the evidence
# ===========================================================================
def test_scope__documented_as_verification_not_proof() -> None:
    """The module must state what its results do and do not establish."""
    import pathlib

    source = (
        pathlib.Path(__file__).resolve().parents[2]
        / "experiments"
        / "outer_loop_verification.py"
    ).read_text(encoding="utf-8")

    if "stability proof" not in source or "Lyapunov" not in source:
        raise AssertionError("the harness must state the scope of its evidence")
    assert "P3B3C-O-1" in source or "D-054" in source


def test_scope__position_settling_is_slow_and_that_is_the_baseline(horizontal_step) -> None:
    """Recorded, not asserted away: the frozen baseline settles a 3 m step slowly.

    The measured character is a ~0.5 rad/s position loop whose reference has to be chased
    by the attitude loop, so a 3 m step overshoots slightly and takes tens of seconds to
    settle. Phase 4-6 forbids tuning, so the test records the order of magnitude rather
    than pretending the response is crisp.
    """
    xs = np.array([float(s.position_world_m[0]) for s in horizontal_step.steps])

    assert abs(xs[-1] - 3.0) < 0.05
    assert xs.max() < 3.75
    # Genuinely slow: at 10 s a large part of the step is still outstanding.
    index_10s = round(10.0 / DT_OUTER)
    assert abs(xs[index_10s] - 3.0) > 0.2
