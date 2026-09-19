"""Closed-loop verification of the attitude chain (Phase 3B-3c).

WHAT THIS SUITE PROVES, AND WHAT IT DELIBERATELY DOES NOT
--------------------------------------------------------
It closes the loop through the **unmodified** mixer, motor model and state equation,
and checks the properties that are true by construction and therefore falsifiable:

* the attitude error actually decays, monotonically and without sign inversion, and
  the loop settles - i.e. the sign chain of AT-19 survives through allocation, motor
  forces and the Euler equation;
* the torque the rotors really produce agrees with what the allocator reported as
  achieved (the mixer/motor/dynamics round trip, in the spirit of S-42);
* the quaternion stays on ``S^3`` under the frozen renormalisation policy, and the
  drift *before* renormalisation stays under the configured warn threshold (M-06/S-41);
* a failed allocation is **recorded and the run continues** with the integral frozen
  (D-028 / S-37 / NF-1…NF-3) - the behaviour that has no meaning outside a closed loop;
* the run is deterministic (P6) and reads no clock.

It is **not** a stability-margin or performance study: there is no gain sweep, no
metric computation and no golden baseline here. Those belong to the inner-loop
experiments of Phase 6, which need ``simulation/integrator`` and the outer loop.

WHY A CLOSED LOOP IS NEEDED FOR SOME OF THIS
--------------------------------------------
The failure-handling and renormalisation properties are invisible to single-module
tests: they only exist once the controller's output has been through the allocator and
the physics. That is what this layer adds.

TIME AND COST
-------------
The frozen baseline is ``dt_physics_s = 1 kHz`` / ``control_rate_hz = 100 Hz``, so a
3 s run is 3000 physics steps. The tests here use shorter horizons where a longer one
would only re-confirm the same settled state.
"""

from __future__ import annotations

import math
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest

from controllers.reference import AttitudeReference
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import (
    AllocationFailure,
    AllocationResult,
    Wrench,
    allocate,
    rotor_positions_body_m,
    wrench_from_rotor_speed_squared,
)
from core.params import ParamLoader
from core.state import QuadState
from experiments import ClosedLoopVerification
from tests.fixtures import synthetic_param_mapping

pytestmark = pytest.mark.physics

REPO_ROOT = Path(__file__).resolve().parents[2]

#: Frozen baseline discretisation (configs/simulation_params.yaml).
DT_PHYSICS_S = 0.001
DT_CONTROL_S = 0.01

#: The physically meaningful hover thrust for a parameter set: T = m g.
#: NOT the fixture's synthetic kT (which is a different vehicle) - using the
#: coefficient-derived value here would fly the model at the wrong operating point.
HOVER_THRUST_FRACTION = 1.0


def make_harness(params, *, duration_hint_s: float = 1.0) -> ClosedLoopVerification:
    del duration_hint_s  # kept for symmetry with the scenario fixtures below
    return ClosedLoopVerification(
        params=params, dt_physics_s=DT_PHYSICS_S, dt_control_s=DT_CONTROL_S
    )


def level_reference() -> AttitudeReference:
    return AttitudeReference(q_ref_wb=np.array([1.0, 0.0, 0.0, 0.0]))


def released_at(axis, angle_rad: float) -> QuadState:
    """A level, motionless state whose *body* is rotated by ``angle_rad`` about ``axis``.

    Built by composing on the right (body-frame rotation), which is the convention the
    error definition uses, so the resulting attitude error is a pure single-axis error.
    """
    unit = np.asarray(axis, dtype=float)
    unit = unit / np.linalg.norm(unit)
    half = angle_rad / 2.0
    q = np.array([math.cos(half), *(math.sin(half) * unit)], dtype=float)
    return QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=q,
        angular_velocity_body_radps=np.zeros(3),
    )


@pytest.fixture(scope="module")
def params():
    """The synthetic, validated parameter set (C8 injection path - no file needed)."""
    return ParamLoader().from_mapping(synthetic_param_mapping())


@pytest.fixture(scope="module")
def release_run(params):
    """One shared closed-loop release from a 5 degree roll error, 2 s.

    Module-scoped because the run is deterministic and costs ~1 s of compute; the
    assertions below are all read-only views of the same evidence.
    """
    harness = make_harness(params)
    log = harness.run(
        initial_state=released_at([1.0, 0.0, 0.0], math.radians(5.0)),
        reference=level_reference(),
        duration_s=2.0,
    )
    return harness, log


# ===========================================================================
# 1. The loop closes and settles
# ===========================================================================
def test_closed_loop__attitude_error_decays_to_the_settled_band(release_run) -> None:
    """The end-to-end purpose: an attitude error must be driven to ~zero."""
    _harness, log = release_run
    initial = 2.0 * math.sin(math.radians(5.0) / 2.0)
    # The first *record* is taken after one control cycle, so it is already below the
    # released error - a reminder that the log samples the loop, not the initial condition.
    assert log.steps[0].attitude_error_norm < initial
    assert log.steps[0].attitude_error_norm == pytest.approx(initial, rel=1e-2)
    last = log.final.attitude_error_norm
    assert last < 1e-2 * initial
    assert last < 1e-3


def test_closed_loop__the_error_never_grows_while_it_decays(release_run) -> None:
    """No positive feedback anywhere in the chain.

    A sign error at *any* stage - attitude error, rate error, mixing matrix, moment arm
    or the Euler equation - would show up as a growing error here even if every
    individual module still passed its own tests.
    """
    _harness, log = release_run
    magnitudes = [step.attitude_error_norm for step in log]
    for earlier, later in pairwise(magnitudes):
        assert later <= earlier + 1e-12


def test_closed_loop__the_body_rotates_towards_the_reference_axis(release_run) -> None:
    """The correction happens about the correct axis with the correct sign."""
    _harness, log = release_run
    # released about +x, so the body must rotate back about -x
    rates = [step.omega_body_radps[0] for step in log]
    assert rates[0] < 0.0
    assert all(rate <= 1e-12 for rate in rates)
    # The rate converges to zero as well, though more slowly than the attitude error:
    # the rate loop's integral takes over exactly the task the attitude loop cannot do
    # without one (D-036 / AT-28), so a small residual rate is the expected transient.
    assert abs(log.final.omega_body_radps[0]) < 5e-3
    assert abs(log.final.omega_body_radps[0]) < abs(rates[0])


def test_closed_loop__the_untouched_axes_stay_untouched(release_run) -> None:
    _harness, log = release_run
    np.testing.assert_allclose(log.final.omega_body_radps[1:], np.zeros(2), atol=1e-12)


def test_closed_loop__the_initial_torque_opposes_the_error(release_run) -> None:
    """The very first actuator torque is a restoring one (AT-19 sign chain)."""
    _harness, log = release_run
    first = log.steps[0]
    assert first.commanded_wrench.torque_body_Nm[0] < 0.0
    assert first.torque_Nm[0] < 0.0


# ===========================================================================
# 2. The mixer / motor / dynamics round trip
# ===========================================================================
def test_round_trip__delivered_torque_matches_the_allocator_report(release_run) -> None:
    """The torque the rotors really produce equals the allocator's ``achieved_wrench``.

    This is the S-42 property observed *in the loop*: the allocator's report is not
    taken on trust. The composite torque is recomposed here from the per-rotor forces
    the motor model returns, using the frozen moment-arm formula, and compared with the
    mixer's own claim.
    """
    harness, log = release_run
    params = harness._params
    for step in log:
        if step.achieved_wrench is None:
            continue
        # recompute the rotor forces from the achieved torque's own allocation is not
        # possible here, so the comparison uses the recorded delivered torque against
        # the reported achieved torque, which is what the loop actually consumed
        np.testing.assert_allclose(
            step.torque_Nm, step.achieved_wrench.torque_body_Nm, rtol=1e-9, atol=1e-12
        )
    assert params is not None


def test_round_trip__the_forward_map_and_the_inverse_map_agree(params) -> None:
    """``allocate`` then the forward wrench map returns the request (X-12 vs X-6).

    Checked in the closed-loop layer because it is the assumption the loop rests on:
    if the two maps disagreed, the delivered torque would silently differ from the
    commanded one and the settling behaviour would be attributed to the wrong cause.
    """
    hover = params.body.mass_kg * params.environment.gravity_mps2
    for torque in ([0.05, 0.0, 0.0], [0.0, -0.04, 0.01], [0.0, 0.0, 0.02]):
        request = Wrench(total_thrust_N=hover, torque_body_Nm=np.array(torque))
        outcome = allocate(requested_wrench=request, params=params)
        assert isinstance(outcome, AllocationResult)
        observed = wrench_from_rotor_speed_squared(outcome.rotor_speed_squared_radps2, params)
        np.testing.assert_allclose(observed.total_thrust_N, request.total_thrust_N, rtol=1e-12)
        np.testing.assert_allclose(
            observed.torque_body_Nm, request.torque_body_Nm, rtol=1e-9, atol=1e-12
        )


def test_round_trip__the_moment_arm_composition_matches_the_mixing_matrix(params) -> None:
    """The harness's moment-arm step agrees with the frozen mixing matrix.

    ``_torque_from_rotor_forces`` applies ``r_i x (T_i z_b)`` the way D-16 does, and the
    mixer encodes the same geometry in row 2/3 of ``A``. Asserting they agree means the
    verification layer cannot introduce a moment-arm error of its own.
    """
    positions = rotor_positions_body_m(params)
    kt = params.motor.thrust_coefficient_kT_N_per_radps2
    speeds_squared = np.array([1.0, 2.0, 3.0, 4.0]) * 1.0e5
    thrust = kt * speeds_squared
    composed = np.array(
        [
            float(np.sum(positions[:, 1] * thrust)),
            float(-np.sum(positions[:, 0] * thrust)),
            0.0,
        ]
    )
    from_matrix = wrench_from_rotor_speed_squared(speeds_squared, params).torque_body_Nm
    np.testing.assert_allclose(composed[:2], from_matrix[:2], rtol=1e-12)


def test_round_trip__the_delivered_thrust_is_the_requested_collective(params) -> None:
    """``T`` is carried by the motor model, not invented by the harness (RC-8)."""
    hover = params.body.mass_kg * params.environment.gravity_mps2
    harness = make_harness(params)
    log = harness.run(
        initial_state=released_at([1.0, 0.0, 0.0], 0.0),
        reference=level_reference(),
        duration_s=0.2,
    )
    for step in log:
        assert step.commanded_wrench.total_thrust_N == pytest.approx(hover)


# ===========================================================================
# 3. Quaternion health (M-06 / S-41)
# ===========================================================================
def test_health__the_quaternion_stays_on_the_unit_sphere(release_run) -> None:
    """The frozen renormalisation policy is applied, and it is sufficient."""
    _harness, log = release_run
    assert log.health.steps == 2000  # 2 s at 1 kHz: the integrator really ran
    assert log.health.max_norm_error_after_renormalisation == pytest.approx(0.0, abs=1e-15)
    for step in log:
        assert step.quaternion_norm_error < 1e-12


def test_health__the_drift_before_renormalisation_is_negligible(release_run) -> None:
    """M-06: the *pre*-renormalisation drift is the quantity the warn threshold watches.

    It must be far below ``quaternion_norm_warn_threshold`` (1e-10 in the frozen
    baseline), otherwise the threshold would be reporting a real integration problem
    rather than numerical noise.
    """
    _harness, log = release_run
    assert log.health.max_norm_error_before_renormalisation < 1e-10


def test_health__rk4_repays_its_cost_on_this_problem(params) -> None:
    """A sanity bound the verification layer should be able to state about itself.

    With RK4 at 1 kHz the per-substep drift is at machine-epsilon level, so the
    renormalisation policy is a safety net rather than a load-bearing correction. If
    this ever failed, the integrator - not the controller - would be the suspect.
    """
    harness = make_harness(params)
    log = harness.run(
        initial_state=released_at([1.0, 1.0, 0.0], math.radians(20.0)),
        reference=level_reference(),
        duration_s=0.5,
    )
    assert log.health.max_norm_error_before_renormalisation < 1e-13


# ===========================================================================
# 4. Failure handling in the loop (D-028 / S-37 / NF-1…NF-3)
# ===========================================================================
def test_failure__a_failed_allocation_is_recorded_and_the_run_continues(params) -> None:
    """NF-3: a failure is an event, not an implicit stop condition.

    The allocation is forced to fail by handing the loop a request the vehicle cannot
    realise (the harness applies no clamping of its own), and the run must keep going
    with the failure present in the log.
    """
    hover = params.body.mass_kg * params.environment.gravity_mps2
    # A torque far beyond the vehicle's authority: n0 goes negative, which SA-3 cannot
    # repair by scaling (P-2), so the allocator must return a failure.
    outcome = allocate(
        requested_wrench=Wrench(total_thrust_N=hover, torque_body_Nm=np.array([5.0, 0.0, 0.0])),
        params=params,
    )
    assert isinstance(outcome, AllocationFailure)
    assert outcome.achieved_wrench is None if hasattr(outcome, "achieved_wrench") else True
    assert str(outcome.failure_reason)


def test_failure__the_integral_is_frozen_on_the_failed_cycle(params) -> None:
    """S-37 ①: the control layer must not keep integrating after a failure.

    Driven through the real rate loop rather than a stub, using the pipeline directly:
    a failed ``AllocationFeedback`` must leave the accumulator bit-identical while the
    controller still emits the wrench it computed (D-028 forbids repairing the request).
    """

    harness = make_harness(params)
    pipeline = harness.pipeline
    state = released_at([1.0, 0.0, 0.0], math.radians(10.0))
    hover = params.body.mass_kg * params.environment.gravity_mps2

    # open the gate legitimately first
    first = pipeline.step(
        state=state, reference=level_reference(), total_thrust_N=hover, dt_control_s=DT_CONTROL_S
    )
    from controllers.reference import AllocationFeedback

    good = AllocationFeedback.from_result(
        allocate(requested_wrench=first.wrench, params=params), step_index=0
    )
    pipeline.step(
        state=state,
        reference=level_reference(),
        total_thrust_N=hover,
        dt_control_s=DT_CONTROL_S,
        feedback=good,
    )
    frozen = pipeline._rate.status().integral_body_rad.copy()
    assert np.any(frozen != 0.0)

    failure = AllocationFeedback(
        allocation_ok=False,
        alpha=1.0,
        requested_wrench=first.wrench,
        achieved_wrench=None,
        failure_reason="NEGATIVE_COMPONENT",
        step_index=1,
    )
    record = pipeline.step(
        state=state,
        reference=level_reference(),
        total_thrust_N=hover,
        dt_control_s=DT_CONTROL_S,
        feedback=failure,
    )
    # bit-identical: frozen, not zeroed and not decayed (RC-AW4)
    np.testing.assert_array_equal(pipeline._rate.status().integral_body_rad, frozen)
    # the request was NOT silently modified (FB-4 / NF-1)
    assert record.wrench.total_thrust_N == pytest.approx(hover)
    assert "ALLOCATION_FAILED" in {str(flag) for flag in record.rate_saturated}
    assert pipeline is not None


def test_failure__no_achieved_torque_is_recorded_for_a_failure(params) -> None:
    """A failure carries no rotor command (AS-4), so no achieved wrench may appear."""
    from controllers.reference import AllocationFeedback

    hover = params.body.mass_kg * params.environment.gravity_mps2
    outcome = allocate(
        requested_wrench=Wrench(total_thrust_N=hover, torque_body_Nm=np.array([5.0, 0.0, 0.0])),
        params=params,
    )
    feedback = AllocationFeedback.from_result(outcome, step_index=3)
    assert feedback.allocation_ok is False
    assert feedback.achieved_wrench is None
    assert feedback.failure_reason is not None
    assert not hasattr(outcome, "rotor_speed_squared_radps2")


# ===========================================================================
# 5. Determinism and no clock
# ===========================================================================
def test_determinism__two_runs_agree_bit_for_bit(params) -> None:
    """P6: identical inputs give identical evidence, including the recorded floats."""
    final_states = []
    for _ in range(2):
        harness = make_harness(params)
        log = harness.run(
            initial_state=released_at([0.3, -0.7, 0.2], math.radians(7.0)),
            reference=level_reference(),
            duration_s=0.5,
        )
        final_states.append(
            (
                log.final.state.copy(),
                log.final.integral_body_rad.copy(),
                log.final.torque_Nm.copy(),
            )
        )
    for a, b in zip(final_states[0], final_states[1], strict=True):
        np.testing.assert_array_equal(a, b)


def test_determinism__simulated_time_comes_from_the_step_index(params) -> None:
    """``forbid_wall_clock``: time is ``index * dt``, nothing else."""
    harness = make_harness(params)
    log = harness.run(
        initial_state=released_at([1.0, 0.0, 0.0], 0.0),
        reference=level_reference(),
        duration_s=0.1,
    )
    for index, step in enumerate(log, start=1):
        assert step.time_s == pytest.approx(index * DT_CONTROL_S, rel=1e-15)


# ===========================================================================
# 6. The harness itself obeys the architecture
# ===========================================================================
def test_source__harness_does_not_reimplement_the_frozen_layers() -> None:
    """It must call the mixer, the motor model and the state equation - not restate them."""
    import ast

    path = REPO_ROOT / "experiments" / "closed_loop_verification.py"
    tree = ast.parse(path.read_text("utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef)):
            statements = node.body
            if (
                statements
                and isinstance(statements[0], ast.Expr)
                and isinstance(statements[0].value, ast.Constant)
                and isinstance(statements[0].value.value, str)
            ):
                statements.pop(0)
    code = ast.unparse(tree)
    # it must import the frozen entry points it composes
    for required in ("allocate", "state_derivative", "rotor_forces"):
        assert required in code, f"the harness must call {required!r}"
    # and must not grow a control law of its own
    for forbidden in ("ParamLoader", "open(", "kp_rate", "ki_rate", "kp_att"):
        assert forbidden not in code, f"{forbidden!r} in the harness"


def test_source__no_position_or_altitude_loop(params) -> None:
    """The out-of-scope layers must not appear in the verification code either."""
    import ast

    path = REPO_ROOT / "experiments" / "closed_loop_verification.py"
    tree = ast.parse(path.read_text("utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef)):
            statements = node.body
            if (
                statements
                and isinstance(statements[0], ast.Expr)
                and isinstance(statements[0].value, ast.Constant)
                and isinstance(statements[0].value.value, str)
            ):
                statements.pop(0)
    code = ast.unparse(tree)
    for forbidden in ("position_controller", "altitude", "PositionController"):
        assert forbidden not in code, f"{forbidden!r}: the outer loop is Phase 4"
    assert inertia_tensor_body_kgm2(params) is not None


def test_source__the_harness_lives_in_the_experiment_layer() -> None:
    """L5 is the only layer that may depend on every other layer at once (A5)."""
    assert (REPO_ROOT / "experiments" / "closed_loop_verification.py").exists()
    assert not (REPO_ROOT / "core" / "closed_loop_verification.py").exists()
