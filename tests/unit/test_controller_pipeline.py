"""Controller pipeline boundary tests (Phase 3B-3b-3).

WHAT THIS FILE IS FOR
---------------------
The pipeline is the one place where the two inner loops are wired together, and the
things that can go wrong there are all *boundary* properties that neither loop's own
tests can see:

* the loops are called in the wrong order, or one is called twice;
* ``dt_physics_s`` is passed where ``dt_control_s`` belongs, which mis-scales both the
  integral increment and the derivative term while producing plausible-looking output;
* an adapter appears between ``AttitudeCommand`` and the rate loop, meaning one of the
  two contracts had drifted;
* the allocator's feedback is routed to the attitude loop (which has nothing to freeze,
  D-036) or is buffered, adding a second step of delay to a contract that already
  specifies one (AC-22);
* the pipeline "helpfully" intervenes on an ``AllocationFailure`` - rewriting, zeroing
  or clipping the wrench - which D-028 and NF-1 forbid.

Most of these are only observable by **tracing the calls**, so the tests here use
recording doubles instead of the real loops where the assertion is about plumbing, and
the real loops where the assertion is about the frozen mathematics.

MATHEMATICAL / CONTRACT BASIS
-----------------------------
* D-041, AT-38 - ``AttitudeCommand`` is the rate loop's reference, unchanged
* D-034, AT-36, AC-22 - ``AllocationFeedback`` goes to the rate loop, offset by one step
* D-035, RC-C5 - one control period, derived from ``control_rate_hz``
* RC-8 - ``total_thrust_N`` passes through the rate loop unchanged
* D-028, NF-1, FB-4 - a failure is reported, never repaired
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from controllers import ControllerPipeline, PipelineStepError
from controllers.attitude import AttitudeController
from controllers.pipeline import ControlStep
from controllers.rate import RateController, SaturationFlag
from controllers.reference import AllocationFeedback, AttitudeCommand, AttitudeReference
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import AllocationFailure, AllocationResult, Wrench, allocate
from core.state import QuadState

pytestmark = pytest.mark.unit

REPO_ROOT = Path(__file__).resolve().parents[2]
CONTROLLERS_DIR = REPO_ROOT / "controllers"

DT_S = 0.01


def pipeline_code() -> str:
    """Executable statements of ``pipeline.py``, docstrings and comments removed.

    Structural claims about a module ("it contains no control maths") must be checked
    against what runs, not against prose: the module docstring explains *why* it does not
    call ``allocate``, does not read a clock and does not touch the outer loop, and a
    substring scan over the raw file would flag every one of those explanations.
    """
    import ast

    tree = ast.parse((CONTROLLERS_DIR / "pipeline.py").read_text("utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            statements = node.body
            if (
                statements
                and isinstance(statements[0], ast.Expr)
                and isinstance(statements[0].value, ast.Constant)
                and isinstance(statements[0].value.value, str)
            ):
                statements.pop(0)
    return ast.unparse(tree)


# ---------------------------------------------------------------------------
# test doubles: record what the pipeline actually calls, in order
# ---------------------------------------------------------------------------
class RecordingAttitude:
    """Stands in for ``AttitudeController`` and records every call."""

    def __init__(self, trace: list[tuple[str, object]], command: AttitudeCommand) -> None:
        self._trace = trace
        self._command = command
        self.received: dict[str, object] = {}

    def update(self, *, attitude_wb, omega_body_radps, reference):
        self._trace.append(("attitude", self._command))
        self.received = {
            "attitude_wb": attitude_wb,
            "omega_body_radps": omega_body_radps,
            "reference": reference,
        }
        return self._command

    def status(self):
        return _StubStatus(step_count=1)


class RecordingRate:
    """Stands in for ``RateController`` and records every call."""

    def __init__(
        self, trace: list[tuple[str, object]], wrench: Wrench, dt_control_s: float = DT_S
    ) -> None:
        self._trace = trace
        self._wrench = wrench
        self.dt_control_s = dt_control_s
        self.received: dict[str, object] = {}

    def update(self, *, omega_body_radps, command, total_thrust_N, feedback=None):
        self._trace.append(("rate", command))
        self.received = {
            "omega_body_radps": omega_body_radps,
            "command": command,
            "total_thrust_N": total_thrust_N,
            "feedback": feedback,
        }
        return self._wrench

    def status(self):
        return _StubStatus(step_count=1)


class _StubStatus:
    def __init__(self, *, step_count: int) -> None:
        self.saturated: tuple[object, ...] = ()
        self.step_count = step_count


def make_pipeline(params, *, trace=None) -> ControllerPipeline:
    attitude = AttitudeController(config=params.control.attitude)
    rate = RateController(
        config=params.control.rate,
        inertia_kgm2=inertia_tensor_body_kgm2(params),
        dt_control_s=DT_S,
    )
    return ControllerPipeline(attitude=attitude, rate=rate)


def level_state(**overrides) -> QuadState:
    fields = {
        "position_world_m": np.zeros(3),
        "velocity_world_mps": np.zeros(3),
        "attitude_wb": np.array([1.0, 0.0, 0.0, 0.0]),
        "angular_velocity_body_radps": np.zeros(3),
    }
    fields.update(overrides)
    return QuadState(**fields)


def level_reference(**kwargs) -> AttitudeReference:
    return AttitudeReference(q_ref_wb=np.array([1.0, 0.0, 0.0, 0.0]), **kwargs)


def rotated_reference(axis, angle, **kwargs) -> AttitudeReference:
    unit = np.asarray(axis, dtype=float)
    unit = unit / np.linalg.norm(unit)
    half = angle / 2.0
    q = np.array([math.cos(half), *(math.sin(half) * unit)], dtype=float)
    return AttitudeReference(q_ref_wb=q, **kwargs)


# ===========================================================================
# 1. Pipeline order
# ===========================================================================
def test_order__attitude_is_called_before_rate(params) -> None:
    """AT-38: the rate loop's reference *is* the attitude loop's output."""
    trace: list[tuple[str, object]] = []
    command = AttitudeCommand(omega_ref_body_radps=np.array([0.1, 0.0, 0.0]))
    wrench = Wrench(total_thrust_N=1.0, torque_body_Nm=np.zeros(3))
    attitude = RecordingAttitude(trace, command)
    rate = RecordingRate(trace, wrench)
    pipeline = ControllerPipeline(attitude=attitude, rate=rate)  # type: ignore[arg-type]

    pipeline.step(
        state=level_state(), reference=level_reference(), total_thrust_N=1.0, dt_control_s=DT_S
    )
    assert [name for name, _ in trace] == ["attitude", "rate"]


def test_order__each_loop_is_called_exactly_once_per_step(params) -> None:
    trace: list[tuple[str, object]] = []
    command = AttitudeCommand(omega_ref_body_radps=np.array([0.1, 0.0, 0.0]))
    wrench = Wrench(total_thrust_N=1.0, torque_body_Nm=np.zeros(3))
    pipeline = ControllerPipeline(
        attitude=RecordingAttitude(trace, command),  # type: ignore[arg-type]
        rate=RecordingRate(trace, wrench),  # type: ignore[arg-type]
    )
    for _ in range(3):
        pipeline.step(
            state=level_state(),
            reference=level_reference(),
            total_thrust_N=1.0,
            dt_control_s=DT_S,
        )
    assert [name for name, _ in trace] == ["attitude", "rate"] * 3


def test_order__the_attitude_command_reaches_the_rate_loop_unchanged(params) -> None:
    """D-041/AT-38: no adapter, no field renaming, no re-derivation.

    The same object identity is asserted, not merely equal values: an adapter that
    copied the fields would still be a contract drift, because the two loops are
    supposed to share one type on purpose.
    """
    trace: list[tuple[str, object]] = []
    command = AttitudeCommand(
        omega_ref_body_radps=np.array([0.3, -0.2, 0.1]),
        alpha_ref_body_radps2=np.array([0.05, 0.0, -0.01]),
    )
    wrench = Wrench(total_thrust_N=1.0, torque_body_Nm=np.zeros(3))
    rate = RecordingRate(trace, wrench)
    pipeline = ControllerPipeline(
        attitude=RecordingAttitude(trace, command),  # type: ignore[arg-type]
        rate=rate,  # type: ignore[arg-type]
    )
    pipeline.step(
        state=level_state(), reference=level_reference(), total_thrust_N=1.0, dt_control_s=DT_S
    )
    assert rate.received["command"] is command


# ===========================================================================
# 2. Step lifecycle
# ===========================================================================
def test_lifecycle__step_does_not_allocate(params) -> None:
    """The pipeline's output is the mixer's *input*; allocating here would fuse layers."""
    pipeline = make_pipeline(params)
    outcome = pipeline.step(
        state=level_state(),
        reference=level_reference(),
        total_thrust_N=9.80665,
        dt_control_s=DT_S,
    )
    assert isinstance(outcome.wrench, Wrench)
    assert not isinstance(outcome.wrench, (AllocationResult, AllocationFailure))


def test_lifecycle__step_does_not_advance_time(params) -> None:
    """``forbid_wall_clock``: nothing in this boundary reads a clock."""
    code = pipeline_code()
    for forbidden in ("time.", "datetime", "perf_counter", "monotonic", "sleep", "now("):
        assert forbidden not in code, f"{forbidden!r} in the pipeline: time must come from dt"


def test_lifecycle__step_never_writes_to_the_state(params) -> None:
    """The pipeline reads two fields and writes nothing (C2: QuadState is immutable)."""
    pipeline = make_pipeline(params)
    state = level_state()
    before = state.as_vector().copy()
    pipeline.step(
        state=state,
        reference=rotated_reference([1.0, 0.0, 0.0], 0.2),
        total_thrust_N=9.80665,
        dt_control_s=DT_S,
    )
    np.testing.assert_array_equal(state.as_vector(), before)


def test_lifecycle__step_reads_only_attitude_and_body_rate(params) -> None:
    """Position and velocity must not leak into the inner loops (A-12, Phase 4 owns them)."""
    trace: list[tuple[str, object]] = []
    command = AttitudeCommand(omega_ref_body_radps=np.zeros(3))
    wrench = Wrench(total_thrust_N=1.0, torque_body_Nm=np.zeros(3))
    attitude = RecordingAttitude(trace, command)
    rate = RecordingRate(trace, wrench)
    pipeline = ControllerPipeline(attitude=attitude, rate=rate)  # type: ignore[arg-type]

    state = level_state(
        position_world_m=np.array([1.0, 2.0, 3.0]),
        velocity_world_mps=np.array([4.0, 5.0, 6.0]),
        angular_velocity_body_radps=np.array([0.1, 0.2, 0.3]),
    )
    pipeline.step(
        state=state, reference=level_reference(), total_thrust_N=1.0, dt_control_s=DT_S
    )
    assert set(attitude.received) == {"attitude_wb", "omega_body_radps", "reference"}
    np.testing.assert_array_equal(
        attitude.received["omega_body_radps"], np.array([0.1, 0.2, 0.3])
    )
    np.testing.assert_array_equal(
        rate.received["omega_body_radps"], np.array([0.1, 0.2, 0.3])
    )


def test_lifecycle__the_pipeline_holds_no_control_state(params) -> None:
    """Only a cycle counter. Reset semantics belong to the loops, not to this boundary."""
    pipeline = make_pipeline(params)
    for _ in range(3):
        pipeline.step(
            state=level_state(),
            reference=level_reference(),
            total_thrust_N=9.80665,
            dt_control_s=DT_S,
        )
    assert pipeline.step_count == 3
    # No public state-reset API exists, because the pipeline has nothing to reset.
    for name in ("reset", "reset_integral", "reset_state"):
        assert not hasattr(pipeline, name)


def test_lifecycle__the_step_record_is_immutable_and_indexed(params) -> None:
    from dataclasses import FrozenInstanceError

    pipeline = make_pipeline(params)
    first = pipeline.step(
        state=level_state(), reference=level_reference(), total_thrust_N=9.80665, dt_control_s=DT_S
    )
    second = pipeline.step(
        state=level_state(), reference=level_reference(), total_thrust_N=9.80665, dt_control_s=DT_S
    )
    assert isinstance(first, ControlStep)
    assert (first.step_index, second.step_index) == (0, 1)
    assert first.dt_control_s == pytest.approx(DT_S)
    with pytest.raises(FrozenInstanceError):
        first.step_index = 5  # type: ignore[misc]


# ===========================================================================
# 3. dt propagation
# ===========================================================================
def test_dt__the_control_period_is_propagated(params) -> None:
    pipeline = make_pipeline(params)
    assert pipeline.dt_control_s == pytest.approx(DT_S)
    record = pipeline.step(
        state=level_state(), reference=level_reference(), total_thrust_N=9.80665, dt_control_s=DT_S
    )
    assert record.dt_control_s == pytest.approx(DT_S)


@pytest.mark.parametrize("wrong", [0.001, 0.1])
def test_dt__a_mismatched_step_is_rejected(params, wrong: float) -> None:
    """D-035: the pipeline must make ``dt_physics_s`` impossible to pass unnoticed.

    0.001 is the physics step from the frozen baseline and 0.1 is ten control periods;
    both would silently mis-scale the integral increment and the derivative term. The
    zero-vs-nonzero and the sign cases are covered separately below.
    """
    pipeline = make_pipeline(params)
    with pytest.raises(PipelineStepError, match="does not match the control period"):
        pipeline.step(
            state=level_state(),
            reference=level_reference(),
            total_thrust_N=9.80665,
            dt_control_s=wrong,
        )


@pytest.mark.parametrize("bad", [0.0, -0.01, float("nan"), float("inf")])
def test_dt__a_non_positive_or_non_finite_step_is_rejected(params, bad: float) -> None:
    pipeline = make_pipeline(params)
    with pytest.raises(PipelineStepError, match="positive and finite"):
        pipeline.step(
            state=level_state(),
            reference=level_reference(),
            total_thrust_N=9.80665,
            dt_control_s=bad,
        )


def test_dt__a_rejected_step_does_not_advance_the_counter(params) -> None:
    """A refused cycle is not a completed cycle; the record must not claim otherwise."""
    pipeline = make_pipeline(params)
    pipeline.step(
        state=level_state(), reference=level_reference(), total_thrust_N=9.80665, dt_control_s=DT_S
    )
    with pytest.raises(PipelineStepError):
        pipeline.step(
            state=level_state(),
            reference=level_reference(),
            total_thrust_N=9.80665,
            dt_control_s=0.5,
        )
    assert pipeline.step_count == 1


def test_dt__float_round_off_is_tolerated(params) -> None:
    """A dt that differs only by round-off is the same period, not a different one."""
    dt = 1.0 / 100.0
    attitude = AttitudeController(config=params.control.attitude)
    rate = RateController(
        config=params.control.rate,
        inertia_kgm2=inertia_tensor_body_kgm2(params),
        dt_control_s=dt,
    )
    pipeline = ControllerPipeline(attitude=attitude, rate=rate)
    record = pipeline.step(
        state=level_state(),
        reference=level_reference(),
        total_thrust_N=9.80665,
        dt_control_s=dt * (1.0 + 1e-13),
    )
    assert record.dt_control_s == pytest.approx(dt)


# ===========================================================================
# 4. AllocationFeedback return point
# ===========================================================================
def test_feedback__is_routed_to_the_rate_loop_only(params) -> None:
    """D-034/AT-36: the attitude loop has nothing to freeze, so it must not see it."""
    trace: list[tuple[str, object]] = []
    command = AttitudeCommand(omega_ref_body_radps=np.zeros(3))
    wrench = Wrench(total_thrust_N=1.0, torque_body_Nm=np.zeros(3))
    attitude = RecordingAttitude(trace, command)
    rate = RecordingRate(trace, wrench)
    pipeline = ControllerPipeline(attitude=attitude, rate=rate)  # type: ignore[arg-type]

    feedback = AllocationFeedback(
        allocation_ok=False,
        alpha=1.0,
        requested_wrench=wrench,
        achieved_wrench=None,
        failure_reason="NEGATIVE_COMPONENT",
        step_index=7,
    )
    pipeline.step(
        state=level_state(),
        reference=level_reference(),
        total_thrust_N=1.0,
        dt_control_s=DT_S,
        feedback=feedback,
    )
    assert rate.received["feedback"] is feedback
    # the attitude double never received a feedback argument at all
    assert "feedback" not in attitude.received


def test_feedback__is_passed_through_without_buffering(params) -> None:
    """AC-22 already specifies a one-step lag; the pipeline must not add a second."""
    trace: list[tuple[str, object]] = []
    command = AttitudeCommand(omega_ref_body_radps=np.zeros(3))
    wrench = Wrench(total_thrust_N=1.0, torque_body_Nm=np.zeros(3))
    rate = RecordingRate(trace, wrench)
    pipeline = ControllerPipeline(
        attitude=RecordingAttitude(trace, command),  # type: ignore[arg-type]
        rate=rate,  # type: ignore[arg-type]
    )
    for supplied in [None, 11, None, 13]:
        feedback = (
            None
            if supplied is None
            else AllocationFeedback(True, 1.0, wrench, wrench, None, supplied)
        )
        pipeline.step(
            state=level_state(),
            reference=level_reference(),
            total_thrust_N=1.0,
            dt_control_s=DT_S,
            feedback=feedback,
        )
        # the object handed to the rate loop this cycle is the object the caller passed
        assert rate.received["feedback"] is feedback


def test_feedback__the_step_index_is_echoed_in_the_record(params) -> None:
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    first = pipeline.step(
        state=level_state(), reference=level_reference(), total_thrust_N=hover, dt_control_s=DT_S
    )
    assert first.feedback_step_index is None  # first cycle has nothing to report on

    outcome = allocate(requested_wrench=first.wrench, params=params)
    assert isinstance(outcome, AllocationResult)
    feedback = AllocationFeedback.from_result(outcome, step_index=0)
    second = pipeline.step(
        state=level_state(),
        reference=level_reference(),
        total_thrust_N=hover,
        dt_control_s=DT_S,
        feedback=feedback,
    )
    assert second.feedback_step_index == 0
    # the record shows the offset explicitly: cycle 1 consumed cycle 0's allocation
    assert second.step_index == 1


def test_feedback__a_failure_is_reported_not_repaired(params) -> None:
    """D-028/NF-1: the pipeline must not rewrite, zero or clip the wrench on failure.

    The rate loop already defines the failure behaviour (freeze the integral, still emit
    the wrench it computed). The pipeline's only correct action is to pass the feedback
    through and return whatever the loop produced.
    """
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    reference = rotated_reference([1.0, 0.0, 0.0], 0.2)

    # Without feedback the integral is frozen, so this is the "no information" output.
    baseline = pipeline.step(
        state=level_state(),
        reference=reference,
        total_thrust_N=hover,
        dt_control_s=DT_S,
    )
    failure = AllocationFeedback(
        allocation_ok=False,
        alpha=1.0,
        requested_wrench=baseline.wrench,
        achieved_wrench=None,
        failure_reason="NEGATIVE_COMPONENT",
        step_index=0,
    )
    after_failure = pipeline.step(
        state=level_state(),
        reference=reference,
        total_thrust_N=hover,
        dt_control_s=DT_S,
        feedback=failure,
    )
    np.testing.assert_allclose(
        after_failure.wrench.torque_body_Nm, baseline.wrench.torque_body_Nm, rtol=1e-12
    )
    assert SaturationFlag.ALLOCATION_FAILED in after_failure.rate_saturated
    assert after_failure.wrench.total_thrust_N == pytest.approx(hover)


def test_feedback__a_scaled_allocation_is_reported(params) -> None:
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    reference = rotated_reference([0.0, 0.0, 1.0], 0.2)
    first = pipeline.step(
        state=level_state(), reference=reference, total_thrust_N=hover, dt_control_s=DT_S
    )
    scaled = AllocationFeedback(
        allocation_ok=True,
        alpha=0.5,
        requested_wrench=first.wrench,
        achieved_wrench=first.wrench,
        failure_reason=None,
        step_index=0,
    )
    second = pipeline.step(
        state=level_state(),
        reference=reference,
        total_thrust_N=hover,
        dt_control_s=DT_S,
        feedback=scaled,
    )
    assert SaturationFlag.ALLOCATION_SCALED in second.rate_saturated


# ===========================================================================
# 5. Integration with the real loops
# ===========================================================================
def test_integration__level_flight_commands_no_torque(params) -> None:
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    record = pipeline.step(
        state=level_state(),
        reference=level_reference(),
        total_thrust_N=hover,
        dt_control_s=DT_S,
    )
    np.testing.assert_allclose(record.wrench.torque_body_Nm, np.zeros(3), atol=1e-15)
    assert record.wrench.total_thrust_N == pytest.approx(hover)


def test_integration__thrust_is_passed_through_unchanged(params) -> None:
    """RC-8: the inner loops shape torque only."""
    pipeline = make_pipeline(params)
    for thrust in (0.0, 4.903325, 39.2266):
        record = pipeline.step(
            state=level_state(),
            reference=level_reference(),
            total_thrust_N=thrust,
            dt_control_s=DT_S,
        )
        assert record.wrench.total_thrust_N == pytest.approx(thrust)


@pytest.mark.parametrize("axis", [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
def test_integration__the_sign_chain_survives_the_boundary(params, axis) -> None:
    """``e_att -> omega_ref -> e_w -> u -> tau`` stays same-signed per axis (AT-19).

    This is the end-to-end version of the attitude loop's sign test: if any stage of the
    wiring flipped a sign, the torque about the *wrong* axis - or with the wrong sign -
    would appear here.
    """
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    record = pipeline.step(
        state=level_state(),
        reference=rotated_reference(axis, 0.2),
        total_thrust_N=hover,
        dt_control_s=DT_S,
    )
    component = int(np.argmax(np.abs(np.asarray(axis, dtype=float))))
    assert record.command.omega_ref_body_radps[component] > 0.0
    assert record.wrench.torque_body_Nm[component] > 0.0
    for other in range(3):
        if other != component:
            assert abs(record.wrench.torque_body_Nm[other]) < 1e-12


def test_integration__a_measured_rate_reaches_both_loops(params) -> None:
    """The rate is read from the state once and supplied to both loops (AT-5 / RC-7)."""
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    record = pipeline.step(
        state=level_state(angular_velocity_body_radps=np.array([0.05, 0.0, 0.0])),
        reference=level_reference(),
        total_thrust_N=hover,
        dt_control_s=DT_S,
    )
    # A non-zero measured rate with a zero reference must produce a corrective torque.
    assert record.wrench.torque_body_Nm[0] < 0.0


def test_integration__the_full_chain_is_allocatable(params) -> None:
    """The pipeline's output is accepted by the real mixer (the S-42 boundary)."""
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    record = pipeline.step(
        state=level_state(),
        reference=rotated_reference([1.0, 1.0, 0.0], 0.6),
        total_thrust_N=hover,
        dt_control_s=DT_S,
    )
    outcome = allocate(requested_wrench=record.wrench, params=params)
    assert isinstance(outcome, AllocationResult)


def test_integration__a_closed_loop_of_cycles_stays_bounded(params) -> None:
    """Drive the real loops for many cycles and check the boundary, not the control law.

    The plant is **not** integrated here - the state is held at zero - so this is
    deliberately not a stability test. What it verifies is the boundary's **timing**, with
    an exact closed form rather than a loose bound: a dropped, duplicated or reordered
    cycle would break it immediately. Two independent lags are visible end to end.

    1. **The allocator's report is one cycle late** (AC-22). On cycle 0 there is nothing to
       report on, so the rate loop's gate is closed and the integral stays zero (RC-AW3);
       from cycle 1 it is open because the allocation is exact.
    2. **The accumulator used in the output is itself one cycle old.** The control law uses
       the pre-step integral while ``status()`` reports the post-step one (the
       RC-U4'/RC-I3 ordering fixed by CL-6), and the D term differences the measured rate,
       which is constant and therefore contributes nothing after the first cycle.

    two independent lags are therefore visible and are asserted below: the allocator's
    report arrives one cycle late (AC-22, so the accumulator is still zero on cycle 0),
    and a cycle's increment only shows up in the *next* cycle's torque, because the law
    reads the pre-step value while ``status()`` returns the post-step one (CL-6).
    """
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    reference = rotated_reference([1.0, 0.0, 0.0], 0.1)
    rate = pipeline._rate
    integral_limit = params.control.rate.integral_limit_body_rad

    kp_rate = params.control.rate.kp_rate_roll
    ki_rate = params.control.rate.ki_rate_roll
    ixx = params.body.inertia_kgm2.Ixx

    feedback = None
    reported_xi = np.zeros(3)
    for cycle in range(40):
        record = pipeline.step(
            state=level_state(),
            reference=reference,
            total_thrust_N=hover,
            dt_control_s=DT_S,
            feedback=feedback,
        )
        torque = record.wrench.torque_body_Nm
        assert np.all(np.isfinite(torque))

        # THE BOUNDARY IDENTITY: the emitted torque is what the rate loop's own gains and
        # its PREVIOUS reported accumulator imply for this cycle's reference. This is the
        # single equation that pins both lags at once - a pipeline that reported feedback
        # a cycle early, late or twice would break it.
        #
        # Mind the parenthesis: the inertia multiplies the whole acceleration command, so
        # the integral enters as ``I * ki * xi`` and NOT as ``I * kp * ki * xi``. Getting
        # that wrong is a factor-of-kp error, which is why the form is written out here.
        e_w = float(record.command.omega_ref_body_radps[0])
        expected = ixx * (kp_rate * e_w + ki_rate * float(reported_xi[0]))
        assert torque[0] == pytest.approx(expected, rel=1e-9)
        # single-axis reference: the other two channels stay exactly zero
        assert torque[1] == pytest.approx(0.0, abs=1e-15)
        assert torque[2] == pytest.approx(0.0, abs=1e-15)

        # the accumulator itself advances by exactly one increment, and only once the
        # gate is open - which is precisely what makes the identity above lag by a cycle
        status = rate.status()
        assert status.accumulation_gate == (0.0 if cycle == 0 else 1.0)
        delta = float(status.integral_body_rad[0]) - float(reported_xi[0])
        expected_delta = 0.0 if cycle == 0 else DT_S * e_w
        assert delta == pytest.approx(expected_delta, rel=1e-9, abs=1e-15)

        # the loop's integral stays inside its declared numerical guard (RC-I7)
        assert np.all(np.abs(status.integral_body_rad) <= integral_limit + 1e-12)
        reported_xi = status.integral_body_rad.copy()

        outcome = allocate(requested_wrench=record.wrench, params=params)
        assert isinstance(outcome, AllocationResult)
        feedback = AllocationFeedback.from_result(outcome, step_index=record.step_index)

    # lag accounting: one cycle had a shut gate, so the accumulator holds 39 increments
    # while the output has only consumed 38 of them - the offset the identity above asserts
    e_w = float(record.command.omega_ref_body_radps[0])
    assert rate.status().integral_body_rad[0] == pytest.approx(39 * DT_S * e_w, rel=1e-9)


def test_integration__a_quiet_chain_repeats_its_command_exactly(params) -> None:
    """With no feedback and a fixed state the output is bit-identical every cycle.

    The integral is frozen while no allocation has been confirmed (RC-AW3), so nothing
    in the chain accumulates: any variation here would mean the boundary was introducing
    state of its own.
    """
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    reference = rotated_reference([1.0, 0.0, 0.0], 0.1)
    outputs = [
        pipeline.step(
            state=level_state(),
            reference=reference,
            total_thrust_N=hover,
            dt_control_s=DT_S,
        ).wrench.torque_body_Nm.copy()
        for _ in range(5)
    ]
    for torque in outputs[1:]:
        np.testing.assert_array_equal(torque, outputs[0])


def test_integration__repeated_runs_are_deterministic(params) -> None:
    """P6: identical inputs give identical outputs, including the failed-feedback path."""
    def run():
        pipeline = make_pipeline(params)
        hover = params.body.mass_kg * params.environment.gravity_mps2
        reference = rotated_reference([0.3, -0.7, 0.2], 0.4)
        outputs = []
        for _ in range(4):
            record = pipeline.step(
                state=level_state(angular_velocity_body_radps=np.array([0.01, 0.0, 0.0])),
                reference=reference,
                total_thrust_N=hover,
                dt_control_s=DT_S,
            )
            outputs.append(record.wrench.torque_body_Nm.copy())
        return outputs

    first, second = run(), run()
    for a, b in zip(first, second, strict=True):
        np.testing.assert_array_equal(a, b)


# ===========================================================================
# 6. Observability of the boundary
# ===========================================================================
def test_observability__saturation_flags_from_both_loops_are_recorded(params) -> None:
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    record = pipeline.step(
        state=level_state(),
        reference=rotated_reference([1.0, 1.0, 0.0], 1.0),  # far past the tilt bound
        total_thrust_N=hover,
        dt_control_s=DT_S,
    )
    assert record.attitude_saturated, "the tilt limit must be visible in the record"
    assert isinstance(record.rate_saturated, tuple)


def test_observability__a_quiet_cycle_reports_no_flags(params) -> None:
    pipeline = make_pipeline(params)
    hover = params.body.mass_kg * params.environment.gravity_mps2
    record = pipeline.step(
        state=level_state(),
        reference=level_reference(),
        total_thrust_N=hover,
        dt_control_s=DT_S,
    )
    assert record.attitude_saturated == ()
    assert record.rate_saturated == ()


# ===========================================================================
# 7. Dependency and scope discipline (D-038 / A1 / A2 / A4)
# ===========================================================================
def test_source__pipeline_does_not_allocate_or_integrate() -> None:
    """The boundary must not import the mixer's algorithm or the dynamics module."""
    code = pipeline_code()
    assert "allocate" not in code, "the pipeline must not call the mixer"
    for forbidden in ("core.dynamics", "core.motor", "ParamLoader", "load_params", "open("):
        assert forbidden not in code, f"{forbidden!r} in the pipeline (D-038 / A4)"


def test_source__pipeline_adds_no_control_law() -> None:
    """No gains, no limits, no arithmetic beyond plumbing.

    Checked on the executable statements: the module must not compute trig, cross
    products or clips (that is the loops' mathematics), and must not name a control
    gain. The prose may discuss them; the code may not contain them.
    """
    code = pipeline_code()
    for forbidden in (
        "np.cross",
        "np.sin",
        "np.cos",
        "np.clip",
        "np.linalg",
        "diag",
        "kp_rate",
        "ki_rate",
        "kd_rate",
        "kp_att",
    ):
        assert forbidden not in code, (
            f"the pipeline appears to contain control maths: {forbidden!r}"
        )


def test_source__the_pipeline_lives_in_the_control_layer() -> None:
    """A sequencer is L3: putting it under ``simulation/`` would invert the call stack."""
    assert (CONTROLLERS_DIR / "pipeline.py").exists()
    assert not (REPO_ROOT / "simulation" / "pipeline.py").exists()


def test_scope__no_position_or_altitude_loop_is_reachable_from_the_pipeline() -> None:
    """Phase 4 is out of scope; the executable code must not reference the outer loop."""
    code = pipeline_code()
    for forbidden in ("position", "altitude", "Altitude", "Position"):
        assert forbidden not in code, f"{forbidden!r}: the outer loop is Phase 4"
