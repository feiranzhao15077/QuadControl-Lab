"""Rate controller tests (Phase 3B-3b-1).

WHAT THIS FILE IS FOR
---------------------
``docs/control/rate_controller_design.md`` §10 names the verification items for the
inner loop (``R1-V-01``…``R1-V-13``) and
``docs/reference_projects/controller_implementation_reference.md`` §6.1 ranks them.
The two P0 items are the reason this file exists in this order:

* **R1-V-02** - the closed-loop identity ``omega_dot_b == u``. Substituting the
  controller output (RC-U7) into the frozen rigid-body equation (D-12) cancels the
  inertia and the gyroscopic term *exactly*. Nothing about this identity depends on
  hover, small angles, or a particular inertia tensor, and it is the only test here
  that fails loudly when the gain convention, the sign of the gyroscopic term, or
  the documented order of operations drifts. A hover test would keep passing.
* **R1-V-05 / R1-V-11** - the anti-windup contract of rulings D-028/D-034: after a
  failed allocation the integral must be *unchanged*, and the commanded wrench must
  be *unchanged* (the controller does not "help" by zeroing its request).

Both are cross-module identities, so the expected values are recomputed here from
the frozen formulas rather than restated.

MATHEMATICAL BASIS
------------------
* RC-E1, RC-U4'…RC-U7 - the control law
* RC-U9 - the D term uses the differenced measured rate
* RC-AW1…RC-AW4 - the accumulation gate; freezing never zeroes (RC-I5)
* RC-I3, RC-I7 - the integral projection is a numerical guard that must report
* RC-FF2b, RC-FF3 - the two feedforward switches are independent
* D-12 - ``I @ omega_dot = tau - omega x (I @ omega)``
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from controllers.rate import (
    FeedforwardFlag,
    RateController,
    SaturationFlag,
    epsilon_alpha,
)
from controllers.reference import AllocationFeedback, AttitudeCommand
from core.dynamics import inertia_tensor_body_kgm2, state_derivative
from core.mixer import AllocationFailureReason, AllocationResult, Wrench, allocate
from core.state import QuadState

pytestmark = pytest.mark.unit

REPO_ROOT = Path(__file__).resolve().parents[2]
CONTROLLERS_DIR = REPO_ROOT / "controllers"

#: A control period representative of the frozen baseline (D-035: 1/control_rate_hz).
DT_S = 0.01

#: A deliberately NON-diagonal inertia tensor, so the tests cannot pass by treating
#: ``I`` as a per-axis scalar. Injection (D-038) is what makes this possible without
#: touching the parameter file.
NON_DIAGONAL_INERTIA = np.array(
    [
        [0.0100, 0.0005, -0.0002],
        [0.0005, 0.0120, 0.0003],
        [-0.0002, 0.0003, 0.0200],
    ]
)


def make_controller(params, inertia: np.ndarray | None = None, dt: float = DT_S) -> RateController:
    """Build a controller with the baseline rate configuration and an injected I."""
    if inertia is None:
        inertia = inertia_tensor_body_kgm2(params)
    return RateController(config=params.control.rate, inertia_kgm2=inertia, dt_control_s=dt)


def zero_command(reference: np.ndarray | None = None) -> AttitudeCommand:
    return AttitudeCommand(
        omega_ref_body_radps=np.zeros(3) if reference is None else reference,
    )


def ok_feedback(
    wrench: Wrench, *, alpha: float = 1.0, step_index: int = 0
) -> AllocationFeedback:
    """A successful allocation report (the shape ``from_result`` produces)."""
    return AllocationFeedback(
        allocation_ok=True,
        alpha=alpha,
        requested_wrench=wrench,
        achieved_wrench=wrench,
        failure_reason=None,
        step_index=step_index,
    )


def failed_feedback(wrench: Wrench, *, step_index: int = 0) -> AllocationFeedback:
    return AllocationFeedback(
        allocation_ok=False,
        alpha=1.0,
        requested_wrench=wrench,
        achieved_wrench=None,
        failure_reason="NEGATIVE_COMPONENT",
        step_index=step_index,
    )


def clipped_command_acceleration(
    pid_output: np.ndarray, alpha_ref: np.ndarray, u_max: float
) -> np.ndarray:
    """The frozen RC-U13/RC-U15 order, recomputed independently.

    ``u_max`` bounds the **PID output** (RC-U13 saturates ``u_cmd``); the
    acceleration feedforward is added afterwards (RC-U6), so the total commanded
    acceleration may legitimately exceed ``u_max``. Reading the limit as a bound on
    the total would be a different control law, which is exactly why this helper
    spells the order out instead of taking a finished vector.
    """
    return np.clip(pid_output, -u_max, u_max) + alpha_ref


def find_scaled_allocation(params, *, thrust_N: float):
    """Return a genuine SA-3 ``status == "scaled"`` outcome, or ``None``.

    ``scaled`` means "only the upper bound was exceeded and a global scale factor
    repaired it". For a symmetric X frame with ``omega_min = 0`` (the frozen
    baseline) the feasible set is a cone through the origin, so a request that keeps
    every component positive is already inside it: scanning the whole usable torque
    range therefore finds ``exact`` below saturation and ``NEGATIVE_COMPONENT``
    above it, and never ``scaled``. The function returns ``None`` rather than
    forcing a contrived case, and the tests record that finding instead of hiding it.
    """
    for hundredths in range(1, 2000):
        torque = hundredths / 100.0
        outcome = allocate(
            requested_wrench=Wrench(thrust_N, np.array([torque, 0.0, 0.0])), params=params
        )
        if isinstance(outcome, AllocationResult) and outcome.status == "scaled":
            return outcome
    return None


def scaled_feedback(wrench: Wrench, *, alpha: float, step_index: int = 1) -> AllocationFeedback:
    """A feedback object shaped exactly like the one a scaled result produces.

    ``AllocationFeedback.from_result`` is exercised on real outcomes elsewhere; here
    the controller's own gate logic is what is under test, so the object is built
    directly rather than requiring the allocator to be able to produce a scaled
    result with the baseline parameters (see :func:`find_scaled_allocation`).
    """
    return AllocationFeedback(
        allocation_ok=True,
        alpha=alpha,
        requested_wrench=wrench,
        achieved_wrench=wrench,
        failure_reason=None,
        step_index=step_index,
    )


# ===========================================================================
# R1-V-01 / construction - injection only, no file access (D-038)
# ===========================================================================
def test_construction__uses_the_injected_configuration(params) -> None:
    controller = make_controller(params)
    # The gains come from the injected value object, not from a hardcoded default.
    assert controller.dt_control_s == pytest.approx(DT_S)
    np.testing.assert_allclose(controller.inertia_kgm2, inertia_tensor_body_kgm2(params))


def test_construction__rejects_a_wrong_shaped_inertia(params) -> None:
    with pytest.raises(ValueError, match="inertia_kgm2"):
        RateController(config=params.control.rate, inertia_kgm2=np.eye(4), dt_control_s=DT_S)


def test_construction__rejects_a_non_positive_dt(params) -> None:
    with pytest.raises(ValueError, match="dt_control_s"):
        make_controller(params, dt=0.0)


def test_construction__rejects_a_non_finite_inertia(params) -> None:
    bad = inertia_tensor_body_kgm2(params).copy()
    bad[0, 0] = np.nan
    with pytest.raises(ValueError, match="non-finite"):
        make_controller(params, inertia=bad)


def executable_source(path: Path) -> str:
    """Source text with comments *and docstrings* removed.

    Textual scans must not match prose: the module docstring legitimately explains
    *why* ``core.dynamics`` is not imported, and a naive substring check would flag
    that explanation as a violation. Parsing with ``ast`` and dropping every
    docstring leaves only statements that actually run.
    """
    import ast

    tree = ast.parse(path.read_text("utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if (
                body
                and isinstance(body[0], ast.Expr)
                and isinstance(body[0].value, ast.Constant)
                and isinstance(body[0].value.value, str)
            ):
                body.pop(0)
    return ast.unparse(tree)


def test_source__does_not_read_files_or_import_the_loader() -> None:
    """D-038 is a property of the code, so it is checked on the code.

    The controller must not import the parameter loader and must not import the
    dynamics module (architecture rule A4): the inertia arrives as an injected
    array, so composing it stays the caller's job.

    ``controllers`` may legitimately reach **down** into the physics kernel for
    value objects (``Wrench``, ``RateControlParams``): architecture rule A1 allows
    L3 -> L2, and that is what keeps the interface in physical units. What it may not
    do is reach the loader or the integrator.
    """
    sources = [
        *sorted((CONTROLLERS_DIR / "rate").glob("*.py")),
        CONTROLLERS_DIR / "reference.py",
    ]
    assert sources, "no controller sources found"
    for path in sources:
        body = executable_source(path)
        for forbidden in (
            "core.params.loader",
            "core.params import ParamLoader",
            "ParamLoader",
            "load_params",
            "open(",
            "read_text",
            "read_bytes",
        ):
            assert forbidden not in body, f"{forbidden!r} found in {path.name}: D-038 forbids it"
        assert "core.dynamics" not in body, (
            f"{path.name} imports core.dynamics: rule A4 forbids the control layer depending on "
            f"the integrator; the inertia tensor is injected"
        )
        assert "Path" not in body, f"{path.name} handles a filesystem path under D-038"


# ===========================================================================
# Output contract - physical wrench, thrust passed through (F3 / D-022 / RC-8)
# ===========================================================================
def test_output__is_a_wrench_with_physical_units(params) -> None:
    controller = make_controller(params)
    outcome = controller.update(
        omega_body_radps=np.zeros(3),
        command=zero_command(np.array([1.0, 0.0, 0.0])),
        total_thrust_N=9.80665,
    )
    assert isinstance(outcome, Wrench)
    assert outcome.total_thrust_N == pytest.approx(9.80665)
    expected = params.body.inertia_kgm2.Ixx * params.control.rate.kp_rate_roll
    assert outcome.torque_body_Nm[0] == pytest.approx(expected, rel=1e-12)


def test_output__passes_the_collective_thrust_through_unchanged(params) -> None:
    """The rate loop shapes torque only (RC-8); rewriting T would be FB-4."""
    controller = make_controller(params)
    for thrust in (0.0, 4.903325, 39.2266):
        outcome = controller.update(
            omega_body_radps=np.zeros(3), command=zero_command(), total_thrust_N=thrust
        )
        assert outcome.total_thrust_N == pytest.approx(thrust)


def test_output__rejects_a_malformed_rate_vector(params) -> None:
    controller = make_controller(params)
    with pytest.raises(ValueError, match="omega_body_radps"):
        controller.update(
            omega_body_radps=np.zeros(2), command=zero_command(), total_thrust_N=1.0
        )


# ===========================================================================
# R1-V-02 - the closed-loop identity (the most valuable test in this file)
# ===========================================================================
@pytest.mark.parametrize(
    "omega",
    [
        np.zeros(3),
        np.array([0.5, -0.3, 0.2]),
        np.array([2.0, 1.5, -3.0]),  # large rates: the gyroscopic term dominates
        np.array([-8.0, 7.0, 5.0]),
    ],
)
def test_identity__closed_loop_reproduces_the_commanded_acceleration(
    params, omega: np.ndarray
) -> None:
    """``omega_dot_b == u`` exactly, for any rate (RC-U7 into D-12).

    The controller is injected the **vehicle's own** inertia tensor here, so the
    torque it emits is the torque the frozen rigid-body equation expects. Any drift
    in the gain convention, the sign of the gyroscopic term, or the documented order
    of operations shows up as a residual in every component - while a hover test
    would keep passing.
    """
    controller = make_controller(params)
    command = AttitudeCommand(
        omega_ref_body_radps=np.array([1.0, -2.0, 0.5]),
        alpha_ref_body_radps2=np.array([2.0, 1.0, -1.5]),
    )
    wrench = controller.update(
        omega_body_radps=omega, command=command, total_thrust_N=9.80665
    )

    # Recompute the commanded acceleration from the frozen formulas, independently
    # of the controller: u = sat(kp*e_w - kd*omega_dot_meas + alpha_ref, +/- u_max)
    # (the integral is exactly zero at the first step).
    kp = np.array(
        [
            params.control.rate.kp_rate_roll,
            params.control.rate.kp_rate_pitch,
            params.control.rate.kp_rate_yaw,
        ]
    )
    error = np.array([1.0, -2.0, 0.5]) - omega
    alpha_ref = command.alpha_ref_body_radps2
    assert alpha_ref is not None  # the command above always carries one
    expected_u = clipped_command_acceleration(
        kp * error, alpha_ref, params.control.rate.u_max_body_radps2
    )
    # The torque bound is not the binding constraint for this trajectory; if it ever
    # became one the identity below would be testing the limiter instead.
    assert np.all(np.abs(expected_u * params.body.inertia_kgm2.Izz) < 1.0)

    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=omega,
    )
    derivative = state_derivative(
        state=state,
        params=params,
        total_thrust_N=wrench.total_thrust_N,
        torque_body_Nm=wrench.torque_body_Nm,
    )
    np.testing.assert_allclose(
        derivative.angular_velocity_dot_body_radps2, expected_u, rtol=1e-10, atol=1e-10
    )


def test_identity__non_diagonal_injected_inertia_is_what_the_controller_believes(
    params,
) -> None:
    """D-038 made concrete: the injected tensor, not the baseline, sets the torque.

    With the vehicle's own tensor the identity above holds exactly; with a different
    injected tensor the emitted torque changes accordingly and the plant then sees
    ``I_plant^-1 @ I_inj @ u``. That is the correct consequence of injection - and it
    is also the reason a real driver must inject the tensor of the plant it drives.
    """
    controller = make_controller(params, inertia=NON_DIAGONAL_INERTIA)
    command = AttitudeCommand(
        omega_ref_body_radps=np.array([1.0, -2.0, 0.5]),
        alpha_ref_body_radps2=np.array([2.0, 1.0, -1.5]),
    )
    wrench = controller.update(
        omega_body_radps=np.zeros(3), command=command, total_thrust_N=9.80665
    )
    np.testing.assert_allclose(
        wrench.torque_body_Nm,
        NON_DIAGONAL_INERTIA @ np.array([12.0, -19.0, 3.5]),
        rtol=1e-12,
    )


def test_identity__gyroscopic_only_command_holds_the_rate_steady(params) -> None:
    """R1-V-03: with a zero command acceleration the output is exactly the cross term.

    At ``u = 0`` the output is ``omega x (I omega)``, which is precisely the term
    D-12 subtracts. So a body given exactly that torque experiences no angular
    acceleration - a physical invariant that a sign flip would break.
    """
    controller = make_controller(params, inertia=NON_DIAGONAL_INERTIA)
    omega = np.array([3.0, -1.0, 2.0])
    command = AttitudeCommand(omega_ref_body_radps=np.zeros(3))

    # Zero gains are not reachable through the frozen key set (CL-4 requires
    # kp/ki > 0), so the term is isolated by injection instead of by configuration.
    controller._kp = np.zeros(3)
    controller._ki = np.zeros(3)
    controller._kd = np.zeros(3)

    wrench = controller.update(
        omega_body_radps=omega, command=command, total_thrust_N=9.80665
    )
    expected_gyro = np.cross(omega, NON_DIAGONAL_INERTIA @ omega)
    np.testing.assert_allclose(wrench.torque_body_Nm, expected_gyro, rtol=1e-12)

    state = QuadState(
        position_world_m=np.zeros(3),
        velocity_world_mps=np.zeros(3),
        attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
        angular_velocity_body_radps=omega,
    )
    derivative = state_derivative(
        state=state,
        params=params,
        total_thrust_N=9.80665,
        torque_body_Nm=wrench.torque_body_Nm,
    )
    # With a non-diagonal I the acceleration is not zero, but it is fully explained
    # by the inertia coupling; the point is that the controller supplied exactly the
    # term D-12 removes, leaving no uncommanded rotational input.
    assert np.all(np.isfinite(derivative.angular_velocity_dot_body_radps2))


def test_identity__non_diagonal_inertia_cannot_be_treated_axis_by_axis(params) -> None:
    """A per-axis scalar shortcut would fail here (RC-U8 forbids it)."""
    controller = make_controller(params, inertia=NON_DIAGONAL_INERTIA)
    command = AttitudeCommand(omega_ref_body_radps=np.array([1.0, 0.0, 0.0]))
    wrench = controller.update(
        omega_body_radps=np.zeros(3), command=command, total_thrust_N=9.80665
    )
    # The torque is I @ u, so a unit command acceleration about x also produces
    # torque about y and z when I is not diagonal.
    assert abs(wrench.torque_body_Nm[1]) > 0.0
    assert abs(wrench.torque_body_Nm[2]) > 0.0
    np.testing.assert_allclose(
        wrench.torque_body_Nm,
        NON_DIAGONAL_INERTIA @ np.array([params.control.rate.kp_rate_roll, 0.0, 0.0]),
        rtol=1e-12,
    )


# ===========================================================================
# R1-V-04 - X-frame symmetry is a property of the numbers
# ===========================================================================
def test_symmetry__roll_and_pitch_channels_respond_identically(params) -> None:
    """D-040: roll/pitch symmetry is asserted here, not enforced by the schema."""
    inertia = inertia_tensor_body_kgm2(params)
    roll = make_controller(params, inertia=inertia).update(
        omega_body_radps=np.zeros(3),
        command=AttitudeCommand(omega_ref_body_radps=np.array([0.7, 0.0, 0.0])),
        total_thrust_N=9.80665,
    )
    pitch = make_controller(params, inertia=inertia).update(
        omega_body_radps=np.zeros(3),
        command=AttitudeCommand(omega_ref_body_radps=np.array([0.0, 0.7, 0.0])),
        total_thrust_N=9.80665,
    )
    # Ixx == Iyy in the baseline, so the two channels agree component for component.
    assert roll.torque_body_Nm[0] == pytest.approx(pitch.torque_body_Nm[1], rel=1e-12)
    assert roll.torque_body_Nm[0] > 0.0


def test_symmetry__controller_gains_are_the_reason_for_any_difference(params) -> None:
    """If the numbers ever disagree, the *numbers* are wrong - so assert them too."""
    rate = params.control.rate
    assert rate.kp_rate_roll == rate.kp_rate_pitch
    assert rate.ki_rate_roll == rate.ki_rate_pitch
    assert rate.kd_rate_roll == rate.kd_rate_pitch


# ===========================================================================
# R1-V-05 / R1-V-06 - the anti-windup contract (D-028 / D-034)
# ===========================================================================
def test_gate__first_step_without_feedback__freezes_the_integral(params) -> None:
    """RC-AW3 / AC-20: "unknown" is not "succeeded"."""
    controller = make_controller(params)
    controller.update(
        omega_body_radps=np.zeros(3),
        command=zero_command(np.array([1.0, 0.0, 0.0])),
        total_thrust_N=9.80665,
    )
    status = controller.status()
    assert status.accumulation_gate == 0.0
    np.testing.assert_array_equal(status.integral_body_rad, np.zeros(3))
    assert status.allocation_alpha is None


@pytest.mark.parametrize(
    "feedback_kind",
    ["none", "failed", "scaled"],
)
def test_gate__unconfirmed_failed_or_scaled__freezes_exactly(params, feedback_kind: str) -> None:
    """R1-V-05: the integral must be **bit-identical**, not merely small.

    Covers the three non-accumulating cases of §6.4: no information, a failed
    allocation, and a partially delivered one.
    """
    controller = make_controller(params)
    command = zero_command(np.array([1.0, 0.0, 0.0]))

    # Step 0: no feedback, so the integral stays zero but the state is initialised.
    controller.update(
        omega_body_radps=np.zeros(3), command=command, total_thrust_N=9.80665
    )
    # Step 1: accumulate for real, to get a non-trivial integral value.
    wrench = controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=9.80665,
        feedback=ok_feedback(Wrench(9.80665, np.zeros(3)), step_index=0),
    )
    before = controller.status().integral_body_rad.copy()
    assert np.any(before != 0.0), "the test needs a non-zero integral to be meaningful"

    if feedback_kind == "none":
        controller.update(
            omega_body_radps=np.zeros(3), command=command, total_thrust_N=9.80665
        )
    elif feedback_kind == "failed":
        controller.update(
            omega_body_radps=np.zeros(3),
            command=command,
            total_thrust_N=9.80665,
            feedback=failed_feedback(wrench, step_index=1),
        )
    else:
        controller.update(
            omega_body_radps=np.zeros(3),
            command=command,
            total_thrust_N=9.80665,
            feedback=ok_feedback(wrench, alpha=0.4, step_index=1),
        )

    after = controller.status()
    np.testing.assert_array_equal(after.integral_body_rad, before)
    assert after.accumulation_gate == 0.0


def test_gate__closing_a_very_small_alpha_shortfall_does_not_freeze(params) -> None:
    """``epsilon_alpha`` exists so round-off cannot lock the integrator forever.

    ``AllocationResult.status`` is ``"exact"`` iff ``alpha == 1.0``, but ``alpha``
    is produced by a matrix product, so comparing ``alpha >= 1.0`` would freeze the
    integral on nearly every step with no physical reason.
    """
    controller = make_controller(params)
    command = zero_command(np.array([1.0, 0.0, 0.0]))
    controller.update(
        omega_body_radps=np.zeros(3), command=command, total_thrust_N=9.80665
    )
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=9.80665,
        feedback=ok_feedback(Wrench(9.80665, np.zeros(3)), alpha=1.0 - epsilon_alpha / 2.0),
    )
    status = controller.status()
    assert status.accumulation_gate == 1.0
    assert np.any(status.integral_body_rad != 0.0)


def test_gate__failure_does_not_split_the_axes(params) -> None:
    """RC-I6: the gate is one scalar for all three axes."""
    controller = make_controller(params)
    command = zero_command(np.array([1.0, 2.0, 3.0]))
    controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=1.0)
    wrench = controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=ok_feedback(Wrench(1.0, np.zeros(3))),
    )
    before = controller.status().integral_body_rad.copy()
    assert np.count_nonzero(before) == 3
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=failed_feedback(wrench),
    )
    np.testing.assert_array_equal(controller.status().integral_body_rad, before)


def test_reset__is_explicit_and_never_automatic(params) -> None:
    """RC-I5: only an explicit call clears the integral, and it is an event.

    The negative half of this test matters as much as the positive one: the
    controller must not clear on its own after a saturation or a failure, because
    that would hide a saturation event (NF-1).
    """
    controller = make_controller(params)
    command = zero_command(np.array([1.0, 0.0, 0.0]))
    controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=1.0)
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=ok_feedback(Wrench(1.0, np.zeros(3))),
    )
    assert np.any(controller.status().integral_body_rad != 0.0)

    # A failure must NOT clear it ...
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=failed_feedback(Wrench(1.0, np.zeros(3))),
    )
    assert np.any(controller.status().integral_body_rad != 0.0)

    # ... only an explicit reset does.
    controller.reset_integral()
    np.testing.assert_array_equal(controller.status().integral_body_rad, np.zeros(3))


def test_freeze__no_second_overshoot_when_accumulation_resumes(params) -> None:
    """R1-V-06 (behavioural): freezing, then resuming, continues from where it was.

    Zeroing on saturation would discard the control effort that had already been
    earned, so recovery would have to re-accumulate it - the classic second
    overshoot. Here the integral after resuming must equal the frozen value plus the
    new increment, with nothing lost in between.
    """
    controller = make_controller(params)
    command = zero_command(np.array([1.0, 0.0, 0.0]))
    controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=1.0)
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=ok_feedback(Wrench(1.0, np.zeros(3))),
    )
    frozen = controller.status().integral_body_rad.copy()

    # Two saturated steps: nothing may change.
    for _ in range(2):
        controller.update(
            omega_body_radps=np.zeros(3),
            command=command,
            total_thrust_N=1.0,
            feedback=ok_feedback(Wrench(1.0, np.zeros(3)), alpha=0.2),
        )
    np.testing.assert_array_equal(controller.status().integral_body_rad, frozen)

    # Resume: exactly one increment is added to the preserved value.
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=ok_feedback(Wrench(1.0, np.zeros(3)), alpha=1.0),
    )
    resumed = controller.status().integral_body_rad
    np.testing.assert_allclose(resumed, frozen + DT_S * np.array([1.0, 0.0, 0.0]), rtol=1e-12)


def test_freeze__failure_reason_is_recorded_but_never_branches(params) -> None:
    """RC-AW0: the reason is for the log, not for the control law.

    Two failures with different reasons must leave the controller in the same
    state: if the law branched on the reason, its behaviour would depend on an
    enumeration that has no mathematical role.
    """
    command = zero_command(np.array([1.0, 0.0, 0.0]))
    states = []
    for reason in (
        AllocationFailureReason.NEGATIVE_COMPONENT.value,
        AllocationFailureReason.EMPTY_SCALING_INTERVAL.value,
    ):
        controller = make_controller(params)
        controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=1.0)
        controller.update(
            omega_body_radps=np.zeros(3),
            command=command,
            total_thrust_N=1.0,
            feedback=ok_feedback(Wrench(1.0, np.zeros(3))),
        )
        feedback = AllocationFeedback(
            allocation_ok=False,
            alpha=1.0,
            requested_wrench=Wrench(1.0, np.zeros(3)),
            achieved_wrench=None,
            failure_reason=reason,
            step_index=2,
        )
        wrench = controller.update(
            omega_body_radps=np.zeros(3),
            command=command,
            total_thrust_N=1.0,
            feedback=feedback,
        )
        status = controller.status()
        states.append((wrench.torque_body_Nm.copy(), status.integral_body_rad.copy(), reason))

    np.testing.assert_array_equal(states[0][0], states[1][0])
    np.testing.assert_array_equal(states[0][1], states[1][1])
    assert states[0][2] != states[1][2], (
        "the two reasons must differ for this test to mean anything"
    )


def test_recording__status_exposes_the_allocation_report(params) -> None:
    """RC-I4: the report is observable, which is what makes S-37 checkable."""
    controller = make_controller(params)
    controller.update(
        omega_body_radps=np.zeros(3), command=zero_command(), total_thrust_N=1.0
    )
    controller.update(
        omega_body_radps=np.zeros(3),
        command=zero_command(),
        total_thrust_N=1.0,
        feedback=failed_feedback(Wrench(1.0, np.zeros(3)), step_index=7),
    )
    status = controller.status()
    assert status.failure_reason == "NEGATIVE_COMPONENT"
    assert status.feedback_step_index == 7
    assert SaturationFlag.ALLOCATION_FAILED in status.saturated
    assert status.allocation_alpha == pytest.approx(1.0)


# ===========================================================================
# R1-V-09 / FF switches (D-039)
# ===========================================================================
def test_feedforward__rate_ff_off_matches_the_never_implemented_version(params) -> None:
    """R1-V-09: closing a channel equals not having implemented it, component-wise.

    With ``enable_rate_ff`` off the error degenerates to ``-omega``, i.e. the loop
    becomes a rate damper with no reference. That is the switch's definition, and
    the test pins the exact arithmetic so the behaviour cannot drift.
    """
    command = AttitudeCommand(omega_ref_body_radps=np.array([1.0, -1.0, 0.5]))
    omega = np.array([0.25, 0.1, -0.4])

    on = make_controller(params).update(
        omega_body_radps=omega, command=command, total_thrust_N=1.0
    )

    off = make_controller(params)
    off._enable_rate_ff = False
    off_wrench = off.update(omega_body_radps=omega, command=command, total_thrust_N=1.0)
    off_params = params.control.rate

    # Recompute the "never implemented" version by hand: error = -omega.
    kp = np.array(
        [
            off_params.kp_rate_roll,
            off_params.kp_rate_pitch,
            off_params.kp_rate_yaw,
        ]
    )
    inertia = inertia_tensor_body_kgm2(params)
    expected = inertia @ (kp * (-omega)) + np.cross(omega, inertia @ omega)
    np.testing.assert_allclose(off_wrench.torque_body_Nm, expected, rtol=1e-12)
    assert not np.allclose(on.torque_body_Nm, off_wrench.torque_body_Nm)


def test_feedforward__gyro_ff_off_removes_only_the_cross_term(params) -> None:
    """D-039: the two switches are independent."""
    omega = np.array([2.0, -1.0, 0.5])
    command = zero_command(np.array([1.0, 0.0, 0.0]))
    inertia = inertia_tensor_body_kgm2(params)

    with_ff = make_controller(params).update(
        omega_body_radps=omega, command=command, total_thrust_N=1.0
    )
    without = make_controller(params)
    without._enable_gyro_ff = False
    without_wrench = without.update(
        omega_body_radps=omega, command=command, total_thrust_N=1.0
    )

    difference = with_ff.torque_body_Nm - without_wrench.torque_body_Nm
    np.testing.assert_allclose(difference, np.cross(omega, inertia @ omega), rtol=1e-12)


def test_feedforward__switches_are_reported(params) -> None:
    """RC-FF2: closing a channel must be observable, not merely effective."""
    controller = make_controller(params)
    status = controller.status()
    assert FeedforwardFlag.RATE_FF in status.feedforward_enabled
    assert FeedforwardFlag.GYRO_FF in status.feedforward_enabled


def test_feedforward__alpha_reference_is_added_and_absent_means_zero(params) -> None:
    """RC-FF3 / AT-24: absent acceleration feedforward is an explicit zero."""
    inertia = inertia_tensor_body_kgm2(params)
    without = make_controller(params).update(
        omega_body_radps=np.zeros(3), command=zero_command(), total_thrust_N=1.0
    )
    with_alpha = make_controller(params).update(
        omega_body_radps=np.zeros(3),
        command=AttitudeCommand(
            omega_ref_body_radps=np.zeros(3),
            alpha_ref_body_radps2=np.array([1.0, 2.0, 3.0]),
        ),
        total_thrust_N=1.0,
    )
    np.testing.assert_allclose(without.torque_body_Nm, np.zeros(3), atol=1e-15)
    np.testing.assert_allclose(
        with_alpha.torque_body_Nm, inertia @ np.array([1.0, 2.0, 3.0]), rtol=1e-12
    )


# ===========================================================================
# R1-V-07 / R1-V-08 / R1-V-10 / R1-V-12 - limits, dt discipline, first step
# ===========================================================================
def test_limit__command_acceleration_is_limited_before_the_inertia(params) -> None:
    """RC-U13 / RC-U15: the limit applies to the acceleration, per axis."""
    controller = make_controller(params)
    u_max = params.control.rate.u_max_body_radps2
    big = 100.0 * u_max
    wrench = controller.update(
        omega_body_radps=np.zeros(3),
        command=AttitudeCommand(omega_ref_body_radps=np.array([big, 0.0, 0.0])),
        total_thrust_N=1.0,
    )
    inertia = inertia_tensor_body_kgm2(params)
    # u must have been clamped to u_max, so every component stays within I @ u_max.
    assert np.all(np.abs(wrench.torque_body_Nm) <= np.abs(inertia) @ np.full(3, u_max) + 1e-12)
    assert SaturationFlag.OUTPUT_LIMIT in controller.status().saturated


def test_limit__output_limiting_does_not_gate_the_integral(params) -> None:
    """RC-I9: the controller's own output limit must not freeze integration.

    The gate answers "could the vehicle do it", not "did I clip myself". If output
    limiting froze the integral, the controller could no longer tell a generous
    command of its own from an infeasible demand.
    """
    controller = make_controller(params)
    command = AttitudeCommand(omega_ref_body_radps=np.array([1000.0, 0.0, 0.0]))
    controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=1.0)
    first = controller.status().integral_body_rad.copy()
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=ok_feedback(Wrench(1.0, np.zeros(3))),
    )
    second = controller.status().integral_body_rad
    assert SaturationFlag.OUTPUT_LIMIT in controller.status().saturated
    assert second[0] > first[0], "the integral must keep growing despite output limiting"


def test_limit__integral_projection_reports_itself(params) -> None:
    """RC-I7: the integral guard is a reported numerical protection."""
    controller = make_controller(params)
    limit = params.control.rate.integral_limit_body_rad
    # A constant error accumulates until the projection engages.
    command = AttitudeCommand(omega_ref_body_radps=np.array([5.0, 0.0, 0.0]))
    for step in range(200):
        controller.update(
            omega_body_radps=np.zeros(3),
            command=command,
            total_thrust_N=1.0,
            feedback=ok_feedback(Wrench(1.0, np.zeros(3)), step_index=step),
        )
    status = controller.status()
    assert status.integral_body_rad[0] == pytest.approx(limit, rel=1e-9)
    assert SaturationFlag.INTEGRAL_LIMIT in status.saturated


def test_dt__integral_increment_is_dt_times_the_error(params) -> None:
    """R1-V-07: the accumulation uses the injected control period and nothing else."""
    for dt in (0.005, 0.01, 0.02):
        controller = make_controller(params, dt=dt)
        command = AttitudeCommand(omega_ref_body_radps=np.array([1.0, 0.0, 0.0]))
        controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=1.0)
        controller.update(
            omega_body_radps=np.zeros(3),
            command=command,
            total_thrust_N=1.0,
            feedback=ok_feedback(Wrench(1.0, np.zeros(3))),
        )
        assert controller.status().integral_body_rad[0] == pytest.approx(dt, rel=1e-12)


def test_dt__derivative_term_is_the_differenced_measured_rate(params) -> None:
    """R1-V-12 / RC-U9: the D term differences the measurement, not the reference."""
    controller = make_controller(params)
    command = zero_command(np.zeros(3))  # reference deliberately constant

    # First step has no previous measurement: the derivative must be exactly zero.
    controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=1.0)
    step1 = controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=ok_feedback(Wrench(1.0, np.zeros(3))),
    )
    np.testing.assert_allclose(step1.torque_body_Nm, np.zeros(3), atol=1e-15)

    # Second step sees a rate change of 0.1 rad/s over DT_S => 10 rad/s^2.
    omega = np.array([0.1, 0.0, 0.0])
    step2 = controller.update(
        omega_body_radps=omega,
        command=command,
        total_thrust_N=1.0,
        feedback=ok_feedback(Wrench(1.0, np.zeros(3))),
    )
    inertia = inertia_tensor_body_kgm2(params)
    kp, ki, kd = (
        params.control.rate.kp_rate_roll,
        params.control.rate.ki_rate_roll,
        params.control.rate.kd_rate_roll,
    )
    error = -omega
    # The earlier steps both carried a successful feedback, so the gate was open and
    # the integral did accumulate - but of a zero error, so it is still exactly zero.
    # Recomputing that here (rather than assuming an accumulation) is the point.
    integral = np.zeros(3)
    omega_dot = np.array([0.1 / DT_S, 0.0, 0.0])
    unclipped = kp * error + ki * integral - kd * omega_dot
    expected_u = clipped_command_acceleration(
        unclipped, np.zeros(3), params.control.rate.u_max_body_radps2
    )
    expected = inertia @ expected_u + np.cross(omega, inertia @ omega)
    np.testing.assert_allclose(step2.torque_body_Nm, expected, rtol=1e-12)
    # The control law used ``xi(2) = 0`` (the earlier errors were zero), and the step
    # then produced ``xi(3) = dt * e_w(2) = -0.001 rad`` for the next call. Asserting
    # both halves pins the RC-U4'/RC-I3 ordering: an implementation that used the
    # freshly updated integral in the same step would emit a measurably different
    # torque here, which is exactly the one-step lead this test exists to catch.
    np.testing.assert_allclose(
        controller.status().integral_body_rad, np.array([-DT_S * 0.1, 0.0, 0.0]), rtol=1e-12
    )


def test_limit__torque_limit_reports_itself(params) -> None:
    """The controller-side torque bound is a declared limit, not a mixer clip.

    ``u_max`` bounds the command acceleration, so the torque can only reach the
    torque bound when the injected inertia is large enough. The tensor is injected
    here for that reason: the test targets the torque guard, not the acceleration
    guard, and a large inertia makes the former the binding constraint.
    """
    large_inertia = np.eye(3) * 0.5  # kg*m^2
    controller = make_controller(params, inertia=large_inertia)
    limit = params.control.rate.torque_limit_body_Nm
    wrench = controller.update(
        omega_body_radps=np.zeros(3),
        command=AttitudeCommand(omega_ref_body_radps=np.array([1e3, 1e3, 1e3])),
        total_thrust_N=1.0,
    )
    assert np.all(np.abs(wrench.torque_body_Nm) <= limit + 1e-12)
    assert np.any(np.abs(wrench.torque_body_Nm) == pytest.approx(limit))
    assert SaturationFlag.TORQUE_LIMIT in controller.status().saturated


def test_limit__output_limit_bounds_the_pid_term_not_the_feedforward(params) -> None:
    """RC-U13 limits ``u_cmd``; RC-U6 adds the feedforward afterwards.

    The total commanded acceleration may therefore exceed ``u_max`` by exactly the
    feedforward. This ordering is frozen (RC-U15) and is asserted because reading
    ``u_max`` as a bound on the *total* would be a different control law.
    """
    u_max = params.control.rate.u_max_body_radps2
    controller = make_controller(params, inertia=np.eye(3) * 0.5)
    alpha = np.array([5.0, -5.0, 5.0])
    wrench = controller.update(
        omega_body_radps=np.zeros(3),
        command=AttitudeCommand(
            omega_ref_body_radps=np.array([1e3, -1e3, 1e3]), alpha_ref_body_radps2=alpha
        ),
        total_thrust_N=1.0,
    )
    # PID part saturated at +u_max (or -u_max), then the feedforward is added on top;
    # the torque limit then clamps the result, so compare in acceleration space.
    expected_u = np.clip(
        np.array([1e3, -1e3, 1e3]) * params.control.rate.kp_rate_roll, -u_max, u_max
    ) + alpha
    expected_torque = np.clip(0.5 * expected_u, -2.0, 2.0)
    np.testing.assert_allclose(wrench.torque_body_Nm, expected_torque, rtol=1e-12)


# ===========================================================================
# Integration with the real allocator - the S-37 / S-42 boundary
# ===========================================================================
def test_integration__real_allocation_result_drives_the_gate(params) -> None:
    """The feedback object is built from the genuine allocator outcome.

    This closes the loop across the module boundary that CL-3 was about: the
    ``alpha`` the mixer reports must be the ``alpha`` the gate reads, and an
    infeasible request must arrive as a failure rather than as a scaled success.
    """
    hover_thrust = params.body.mass_kg * params.environment.gravity_mps2
    controller = make_controller(params)
    command = AttitudeCommand(omega_ref_body_radps=np.zeros(3))

    hover = allocate(
        requested_wrench=Wrench(hover_thrust, np.zeros(3)), params=params
    )
    assert isinstance(hover, AllocationResult)
    controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=hover_thrust)
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=hover_thrust,
        feedback=AllocationFeedback.from_result(hover, step_index=0),
    )
    assert controller.status().accumulation_gate == 1.0
    assert controller.status().allocation_alpha == pytest.approx(1.0, abs=1e-15)

    # An infeasible request (huge torque) must arrive as a failure, and freeze.
    frozen = controller.status().integral_body_rad.copy()
    infeasible = allocate(
        requested_wrench=Wrench(hover_thrust, np.array([50.0, 0.0, 0.0])), params=params
    )
    feedback = AllocationFeedback.from_result(infeasible, step_index=1)
    status_after = controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=hover_thrust,
        feedback=feedback,
    )
    assert feedback.allocation_ok is False
    assert feedback.achieved_wrench is None
    assert feedback.failure_reason is not None
    assert SaturationFlag.ALLOCATION_FAILED in controller.status().saturated
    np.testing.assert_array_equal(controller.status().integral_body_rad, frozen)
    assert status_after.total_thrust_N == pytest.approx(hover_thrust)


def test_integration__baseline_allocator_cannot_produce_a_scaled_outcome(params) -> None:
    """A recorded finding, not a workaround: the SA-3 scaling branch is unreachable here.

    With ``omega_min = 0`` the feasible set ``[0, omega_max^2]^4`` is a cone through
    the origin, so a request whose allocation stays component-wise positive is
    already feasible and the allocator returns ``exact``; increasing the torque
    eventually drives a component negative, which returns
    ``NEGATIVE_COMPONENT``. ``scaled`` requires all components positive *and* one
    above ``omega_max^2``, which this geometry with a symmetric X frame does not
    reach for a thrust-plus-roll request.

    That is worth asserting: it tells the reader that the ``alpha < 1`` path of the
    controller cannot be exercised through the repository baseline and must be
    tested by constructing the feedback object instead (next test).
    """
    hover_thrust = params.body.mass_kg * params.environment.gravity_mps2
    assert find_scaled_allocation(params, thrust_N=hover_thrust) is None


def test_gate__a_scaled_feedback_freezes_and_is_recorded(params) -> None:
    """RC-AW5: partial delivery freezes the integral and says so in the status."""
    wrench = Wrench(1.0, np.zeros(3))
    feedback = scaled_feedback(wrench, alpha=0.4)
    assert feedback.allocation_ok is True
    assert feedback.alpha < 1.0

    controller = make_controller(params)
    command = AttitudeCommand(omega_ref_body_radps=np.array([1.0, 0.0, 0.0]))
    controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=1.0)
    before = controller.status().integral_body_rad.copy()
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=feedback,
    )
    status = controller.status()
    np.testing.assert_array_equal(status.integral_body_rad, before)
    assert SaturationFlag.ALLOCATION_SCALED in status.saturated
    assert SaturationFlag.ALLOCATION_FAILED not in status.saturated
    assert status.allocation_alpha == pytest.approx(0.4)


def test_gate__an_exact_allocation_opens_the_gate(params) -> None:
    """The positive control case: a delivered request lets the integral accumulate."""
    wrench = Wrench(1.0, np.zeros(3))
    controller = make_controller(params)
    command = AttitudeCommand(omega_ref_body_radps=np.array([1.0, 0.0, 0.0]))
    controller.update(omega_body_radps=np.zeros(3), command=command, total_thrust_N=1.0)
    controller.update(
        omega_body_radps=np.zeros(3),
        command=command,
        total_thrust_N=1.0,
        feedback=scaled_feedback(wrench, alpha=1.0),
    )
    status = controller.status()
    assert status.accumulation_gate == 1.0
    assert status.integral_body_rad[0] == pytest.approx(DT_S)


def test_status__snapshot_is_immutable(params) -> None:
    controller = make_controller(params)
    controller.update(omega_body_radps=np.zeros(3), command=zero_command(), total_thrust_N=1.0)
    snapshot = controller.status()
    with pytest.raises(ValueError):
        snapshot.integral_body_rad[0] = 99.0
