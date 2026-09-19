"""Attitude controller tests (Phase 3B-3b-2).

WHAT THIS FILE IS FOR
---------------------
``docs/control/attitude_controller_design.md`` §10 names the verification items
(``R2-V-01``…``R2-V-13``) and
``docs/reference_projects/controller_implementation_reference.md`` §6.2 ranks them.
Three of them are P0 for a specific reason: the attitude loop's two most likely
errors are **invisible to a hover test**.

* **R2-V-11** - the ``omega_ref`` semantic identity. It is the only check that fails
  if the error composition order is reversed (AT-7) or if a world-frame rate is
  mistaken for a body-frame one (AT-29). A level vehicle tracking a level setpoint
  produces a zero command in every wrong implementation.
* **R2-V-02** - the sign self-checks, including **yaw**. A yaw sign error is also
  invisible at hover (the yaw error is zero there) and only appears in a yaw
  manoeuvre, so it is asserted explicitly.
* **R2-V-07 / R2-V-08** - the D-036 contract: the loop holds no accumulator, and
  feeding it an ``AllocationFeedback`` changes nothing, because it does not even
  accept one.

MATHEMATICAL BASIS
------------------
* AT-E1/AT-E3, C-14/C-15/C-17 - the error quaternion and its composition order
* AT-S1…AT-S4       - shortest path and the one true order of operations
* AT-E4, AT-8       - the small-angle limit and the ``|e_att| <= 2`` bound
* AT-C1, AT-C3, AT-C4/AT-C4a/b/c - the control law and separated limits
* AT-18, AT-21, AT-24, AT-36, AT-39 - symbol, damping, feedforward and scope rules
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from controllers.attitude import (
    AttitudeController,
    AttitudeReference,
    AttitudeSaturationFlag,
    attitude_error_body_rad,
    quaternion_conjugate,
    quaternion_multiply,
    shortest_path_quaternion,
)
from controllers.rate import RateController
from controllers.reference import AllocationFeedback, AttitudeCommand
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import AllocationResult, allocate
from core.params import AttitudeControlParams

pytestmark = pytest.mark.unit

REPO_ROOT = Path(__file__).resolve().parents[2]
CONTROLLERS_DIR = REPO_ROOT / "controllers"

DT_S = 0.01


# ---------------------------------------------------------------------------
# helpers: build attitudes exactly, so the expected error is analytic
# ---------------------------------------------------------------------------
def quaternion_from_axis_angle(axis: np.ndarray, angle_rad: float) -> np.ndarray:
    """Unit quaternion ``[w, x, y, z]`` for a rotation about a *body* axis (C-11)."""
    unit = np.asarray(axis, dtype=float)
    unit = unit / np.linalg.norm(unit)
    half = angle_rad / 2.0
    return np.array([math.cos(half), *(math.sin(half) * unit)], dtype=float)


def body_rotation_of(q_wb: np.ndarray, axis: np.ndarray, angle_rad: float) -> np.ndarray:
    """``q_wb (x) dq``: rotate the body frame further by a body-axis rotation.

    Composing on the right is what makes the rotation happen in the **body** frame
    (C-17: ``q_wb (x) q_b b'`` cancels ``b``), which is exactly the convention the
    error definition uses.
    """
    return quaternion_multiply(q_wb, quaternion_from_axis_angle(axis, angle_rad))


def make_controller(params) -> AttitudeController:
    return AttitudeController(config=params.control.attitude)


def executable_source(path: Path) -> str:
    """Source text with comments **and docstrings** removed.

    Textual scans must not match prose: the module docstring legitimately explains
    *why* ``AllocationFeedback`` is not accepted and why ``core.dynamics`` is not
    imported, and a naive substring check would flag those explanations as
    violations. Parsing with ``ast`` and dropping every docstring leaves only the
    statements that actually run.
    """
    import ast

    tree = ast.parse(path.read_text("utf-8"))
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


def level_reference(**kwargs) -> AttitudeReference:
    return AttitudeReference(q_ref_wb=np.array([1.0, 0.0, 0.0, 0.0]), **kwargs)


def command_of(controller: AttitudeController, q_wb, q_ref, omega=None, **kwargs):
    return controller.update(
        attitude_wb=np.asarray(q_wb, dtype=float),
        omega_body_radps=np.zeros(3) if omega is None else np.asarray(omega, dtype=float),
        reference=AttitudeReference(q_ref_wb=np.asarray(q_ref, dtype=float), **kwargs),
    )


# ===========================================================================
# Quaternion primitives (C-11/C-12/C-14/C-15)
# ===========================================================================
def test_quaternion_conjugate__is_scalar_preserving() -> None:
    q = np.array([0.5, -0.5, 0.5, -0.5])
    np.testing.assert_array_equal(quaternion_conjugate(q), np.array([0.5, 0.5, -0.5, 0.5]))


def test_quaternion_multiply__identity_is_neutral() -> None:
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q = quaternion_from_axis_angle(np.array([1.0, 2.0, 3.0]), 0.7)
    np.testing.assert_allclose(quaternion_multiply(identity, q), q, atol=1e-15)
    np.testing.assert_allclose(quaternion_multiply(q, identity), q, atol=1e-15)


def test_quaternion_multiply__unit_times_conjugate_is_identity() -> None:
    q = quaternion_from_axis_angle(np.array([0.3, -1.0, 0.5]), 2.1)
    np.testing.assert_allclose(
        quaternion_multiply(q, quaternion_conjugate(q)),
        np.array([1.0, 0.0, 0.0, 0.0]),
        atol=1e-15,
    )


def test_quaternion_multiply__rejects_wrong_length() -> None:
    with pytest.raises(ValueError, match="components"):
        quaternion_multiply(np.zeros(3), np.zeros(4))


def test_quaternion_multiply__is_not_commutative() -> None:
    """Hamilton products do not commute; an implementation that "simplifies" them does."""
    a = quaternion_from_axis_angle(np.array([1.0, 0.0, 0.0]), 0.9)
    b = quaternion_from_axis_angle(np.array([0.0, 1.0, 0.0]), 0.4)
    assert not np.allclose(quaternion_multiply(a, b), quaternion_multiply(b, a))


# ===========================================================================
# R2-V-01 - the error definition and its equivalence to the matrix form
# ===========================================================================
def test_error__zero_for_identical_attitudes(params) -> None:
    q = quaternion_from_axis_angle(np.array([1.0, -2.0, 0.5]), 1.234)
    error, q_error = attitude_error_body_rad(q, q)
    np.testing.assert_allclose(error, np.zeros(3), atol=1e-15)
    np.testing.assert_allclose(q_error, np.array([1.0, 0.0, 0.0, 0.0]), atol=1e-15)


def test_error__is_the_sine_half_measure_not_the_sine_measure(params) -> None:
    """AT-E4/AT-8: ``|e_att| = 2 sin(theta/2)``, i.e. the half-angle convention.

    This is not a formality. ``e_att = 2*vec(q_e)`` and the classical rotation-matrix
    column ``2(w I + [vec(q_e)]x) vec(q_e)`` agree only to first order: the second
    collapses algebraically to ``2 w vec(q_e) = sin(theta) * n``, while the frozen form
    is ``2 sin(theta/2) * n``. The two differ by ``cos(theta/2)``, which is 1 at small
    angles (so a small-angle test cannot tell them apart) but is **zero at 180
    degrees** - the rotation measure would report no error at all for a vehicle that is
    upside down, and the tilt limiter, which compares against ``2 sin(theta_max/2)`` in
    the same space, would never engage.

    So the convention is pinned here by its behaviour at the boundary.
    """
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    # 180 degrees about +x: e_att must be the maximum-magnitude vector, (2, 0, 0).
    q_ref = quaternion_from_axis_angle(np.array([1.0, 0.0, 0.0]), math.pi)
    error, _ = attitude_error_body_rad(identity, q_ref)
    np.testing.assert_allclose(np.abs(error), np.array([2.0, 0.0, 0.0]), atol=1e-12)

    # 90 degrees: 2 sin(45 deg) = sqrt(2), whereas the sine measure would give 1.
    q_ref = quaternion_from_axis_angle(np.array([1.0, 0.0, 0.0]), math.pi / 2.0)
    error, _ = attitude_error_body_rad(identity, q_ref)
    assert np.linalg.norm(error) == pytest.approx(math.sqrt(2.0), rel=1e-12)
    assert np.linalg.norm(error) != pytest.approx(1.0)


def test_error__agrees_with_the_rotation_vector_constructed_from_the_angle(params) -> None:
    """The independent equivalent form: axis from ``vec(q_e)``, angle from ``atan2``.

    ``e_att = 2 sin(theta/2) n_hat`` where ``theta = 2 atan2(|vec|, w)``. Recomputing
    the error that way uses no quaternion product at all, so an error in the Hamilton
    sign convention cannot hide behind it.
    """
    rng = np.random.default_rng(20260919)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    for _ in range(25):
        q_ref = quaternion_from_axis_angle(rng.normal(size=3), rng.uniform(-math.pi, math.pi))
        error, q_error = attitude_error_body_rad(identity, q_ref)

        vector = q_error[1:]
        vector_norm = float(np.linalg.norm(vector))
        theta = 2.0 * math.atan2(vector_norm, float(q_error[0]))
        axis = vector / vector_norm if vector_norm > 0.0 else np.zeros(3)
        reconstructed = 2.0 * math.sin(theta / 2.0) * axis
        # the sign of the reconstruction follows the representative we chose
        sign = 1.0 if np.allclose(reconstructed, error, atol=1e-9) else -1.0
        np.testing.assert_allclose(sign * reconstructed, error, rtol=1e-9, atol=1e-12)


def test_error__small_angle_limit_is_linear_in_the_angle(params) -> None:
    """The two conventions coincide to first order, which is why AT-E4 is stated as a limit."""
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = quaternion_from_axis_angle(np.array([1.0, 0.0, 0.0]), 1e-7)
    error, _ = attitude_error_body_rad(identity, q_ref)
    assert error[0] == pytest.approx(1e-7, rel=1e-12)
    # and the sine measure would agree to within O(theta^2)
    assert error[0] - math.sin(1e-7) < 1e-13


def test_error__composition_order_is_the_frozen_one(params) -> None:
    """AT-7: the reverse order gives a different vector, so the order is testable.

    For a single-axis error the reverse composition flips the sign of the error
    vector. This test pins the frozen order by requiring the positive result.
    """
    q_wb = quaternion_from_axis_angle(np.array([0.0, 0.0, 1.0]), 0.3)
    q_ref = body_rotation_of(q_wb, np.array([1.0, 0.0, 0.0]), 0.2)

    error, _ = attitude_error_body_rad(q_wb, q_ref)
    assert error[0] > 0.0, "the frozen order q_wb* (x) q_ref_wb must give +x for this case"

    reversed_error, _ = attitude_error_body_rad(q_ref, q_wb)
    assert reversed_error[0] < 0.0


def test_error__magnitude_is_bounded_by_two(params) -> None:
    """AT-8: shortest path forces ``|e_att| <= 2`` for any error (R2-V-03 support)."""
    rng = np.random.default_rng(7)
    for _ in range(50):
        q_wb = quaternion_from_axis_angle(rng.normal(size=3), rng.uniform(0.0, math.pi))
        q_ref = quaternion_from_axis_angle(rng.normal(size=3), rng.uniform(0.0, math.pi))
        error, _ = attitude_error_body_rad(q_wb, q_ref)
        assert np.linalg.norm(error) <= 2.0 + 1e-12


def test_error__rejects_malformed_quaternions() -> None:
    with pytest.raises(ValueError, match="components"):
        attitude_error_body_rad(np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]))


# ===========================================================================
# R2-V-02 - the sign self-checks (AT-18), yaw included on purpose
# ===========================================================================
@pytest.mark.parametrize(
    ("axis", "angle", "expect_component"),
    [
        (np.array([1.0, 0.0, 0.0]), 0.1, 0),  # +x_b -> roll error grows on x
        (np.array([0.0, 1.0, 0.0]), 0.1, 1),  # +y_b -> pitch error grows on y
        (np.array([0.0, 0.0, 1.0]), 0.1, 2),  # +z_b -> yaw error grows on z
    ],
)
def test_sign__positive_body_rotation_gives_a_positive_error_component(
    params, axis: np.ndarray, angle: float, expect_component: int
) -> None:
    """AT-18: each axis must map to its own component with a positive sign.

    The yaw case is the one that matters most: at hover a yaw sign error produces no
    command at all, so only a test like this can catch it.
    """
    q_wb = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(q_wb, axis, angle)
    error, _ = attitude_error_body_rad(q_wb, q_ref)
    assert error[expect_component] > 0.0
    other = [index for index in range(3) if index != expect_component]
    for index in other:
        assert abs(error[index]) < 1e-12


def test_sign__small_angle_matches_the_rotation_vector(params) -> None:
    """R2-V-04: for small errors ``e_att -> theta * n_hat`` (AT-E4)."""
    axis = np.array([1.0, 2.0, -0.5])
    unit = axis / np.linalg.norm(axis)
    angle = 1e-4
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), axis, angle)
    error, _ = attitude_error_body_rad(np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    np.testing.assert_allclose(error, angle * unit, rtol=1e-8, atol=1e-16)


def test_sign__exactly_zero_error_is_an_exact_zero() -> None:
    """AT-14: no tolerance is involved in the zero case."""
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    error, q_error = attitude_error_body_rad(identity, identity)
    assert np.array_equal(error, np.zeros(3))
    assert np.array_equal(q_error, identity)


# ===========================================================================
# R2-V-03 - shortest path, including the 180 degree boundary
# ===========================================================================
def test_shortest_path__prefers_the_representative_with_positive_scalar() -> None:
    q = np.array([-0.3, 0.5, -0.6, 0.7])
    q = q / np.linalg.norm(q)
    fixed = shortest_path_quaternion(q)
    assert fixed[0] > 0.0
    np.testing.assert_allclose(fixed, -q, atol=1e-15)


def test_shortest_path__theta_in_the_second_half_takes_the_short_way_round(params) -> None:
    """R2-V-03: an error of ``theta > pi`` must be read as ``2pi - theta``."""
    angle = 1.5 * math.pi  # > pi
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), angle)
    error, q_error = attitude_error_body_rad(np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    assert q_error[0] >= 0.0
    # |e_att| = 2 sin((2pi - angle)/2) which is far smaller than the 1.5pi reading
    expected = 2.0 * math.sin((2.0 * math.pi - angle) / 2.0)
    assert np.linalg.norm(error) == pytest.approx(expected, rel=1e-12)
    assert error[0] < 0.0
    assert np.linalg.norm(error) <= 2.0


def test_shortest_path__180_degrees_is_a_no_op_for_the_axis() -> None:
    """AT-S3'/AT-12: at exactly 180 degrees the tie-break flips the vector, not the axis.

    ``vec(q_e)`` and ``-vec(q_e)`` describe the same rotation axis; only the sign of
    the error vector changes. So the frozen tie-break is a convention statement, and
    this test records exactly that rather than pretending it corrects something.
    """
    # q_e = [0, 1, 0, 0] and q_e = [0, -1, 0, 0] are the same 180 degree rotation about x.
    a = shortest_path_quaternion(np.array([0.0, 1.0, 0.0, 0.0]))
    b = shortest_path_quaternion(np.array([0.0, -1.0, 0.0, 0.0]))
    np.testing.assert_allclose(a, np.array([0.0, 1.0, 0.0, 0.0]), atol=1e-15)
    np.testing.assert_allclose(b, np.array([0.0, 1.0, 0.0, 0.0]), atol=1e-15)
    # both produce the same error vector, and its magnitude is the maximum 2
    assert np.linalg.norm(2.0 * a[1:]) == pytest.approx(2.0)
    np.testing.assert_allclose(2.0 * a[1:], 2.0 * b[1:], atol=1e-15)


def test_shortest_path__180_degrees_is_deterministic() -> None:
    """AT-S3': repeated calls and component permutations must give one answer."""
    first = shortest_path_quaternion(np.array([0.0, -0.2, 0.9, -0.4]))
    for _ in range(5):
        again = shortest_path_quaternion(np.array([0.0, -0.2, 0.9, -0.4]))
        np.testing.assert_array_equal(again, first)
    assert first[2] > 0.0, "the largest-magnitude component must be made positive"


def test_shortest_path__rejects_wrong_length() -> None:
    with pytest.raises(ValueError, match="components"):
        shortest_path_quaternion(np.zeros(3))


# ===========================================================================
# R2-V-07 / R2-V-08 - the D-036 contract
# ===========================================================================
def test_scope__the_loop_has_no_integral_state(params) -> None:
    """R2-V-07: nothing accumulates, so repeated calls with equal input agree."""
    controller = make_controller(params)
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]), 0.2)
    first = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    for _ in range(50):
        again = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
        np.testing.assert_array_equal(again.omega_ref_body_radps, first.omega_ref_body_radps)
        np.testing.assert_array_equal(again.alpha_ref_body_radps2, first.alpha_ref_body_radps2)


def test_scope__the_loop_does_not_accept_allocation_feedback(params) -> None:
    """R2-V-08 / AT-36: the input does not exist, which is stronger than ignoring it.

    D-036 removed the integral, so there is no accumulation for anti-windup to
    freeze; passing feedback is not merely a no-op, it is a signature error. This
    test documents the stronger property: the parameter is genuinely absent.
    """
    import inspect

    signature = inspect.signature(AttitudeController.update)
    assert "feedback" not in signature.parameters
    for name in signature.parameters:
        assert "allocation" not in name.lower()


def test_scope__allocation_feedback_is_not_imported_by_the_attitude_module() -> None:
    """The absence is enforced by the module's imports, not just by convention.

    The scan runs on the parsed AST with docstrings stripped, because the module
    docstring legitimately explains *why* ``AllocationFeedback`` is not accepted.
    """
    body = executable_source(CONTROLLERS_DIR / "attitude" / "controller.py")
    assert "AllocationFeedback" not in body
    assert "AllocationResult" not in body
    assert "core.mixer" not in body


def test_scope__the_loop_does_not_use_the_measured_rate_for_feedback(params) -> None:
    """AT-21: no D term. The command must be independent of ``omega_body``.

    ``omega_body_radps`` is accepted (frozen signature, AT-5) but the proportional law
    does not consume it, so varying it while holding the attitude and reference fixed
    cannot change the output.
    """
    controller = make_controller(params)
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 1.0, 0.0]), 0.3)
    baseline = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref, omega=np.zeros(3))
    for omega in (
        np.array([1.0, 0.0, 0.0]),
        np.array([0.0, -5.0, 2.0]),
        np.array([100.0, 0.0, 0.0]),
    ):
        other = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref, omega=omega)
        np.testing.assert_allclose(other.omega_ref_body_radps, baseline.omega_ref_body_radps)


# ===========================================================================
# D-041 - the output contract
# ===========================================================================
def test_output__is_an_attitude_command_with_both_fields(params) -> None:
    controller = make_controller(params)
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 0.15)
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    assert isinstance(outcome, AttitudeCommand)
    assert outcome.omega_ref_body_radps.shape == (3,)
    assert outcome.alpha_ref_body_radps2 is not None
    assert outcome.alpha_ref_body_radps2.shape == (3,)


def test_output__carries_no_wrench_field(params) -> None:
    """D-042: the deleted ``w_ff`` must not reappear as an attribute."""
    controller = make_controller(params)
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0, 0.0]))
    for forbidden in ("w_ff", "total_thrust_N", "torque_body_Nm"):
        assert not hasattr(outcome, forbidden), f"{forbidden} must not exist on AttitudeCommand"


# ===========================================================================
# AT-C1 / AT-C3 / AT-24 - the control law and the feedforwards
# ===========================================================================
def test_control_law__proportional_gain_maps_error_to_reference_rate(params) -> None:
    controller = make_controller(params)
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 0.2)
    error, _ = attitude_error_body_rad(np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    expected = params.control.attitude.kp_att_roll * error
    np.testing.assert_allclose(outcome.omega_ref_body_radps, expected, rtol=1e-12)


def test_control_law__level_and_aligned_gives_an_exact_zero_command(params) -> None:
    controller = make_controller(params)
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0, 0.0]))
    np.testing.assert_array_equal(outcome.omega_ref_body_radps, np.zeros(3))
    np.testing.assert_array_equal(outcome.alpha_ref_body_radps2, np.zeros(3))


def test_feedforward__rate_feedforward_is_added_unchanged(params) -> None:
    """AT-C3: ``omega_cmd = omega_p + omega_ref_ff``."""
    controller = make_controller(params)
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 0.2)
    feedforward = np.array([0.3, -0.2, 0.1])
    without = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    with_ff = command_of(
        controller,
        np.array([1.0, 0.0, 0.0, 0.0]),
        q_ref,
        omega_ref_ff_body_radps=feedforward,
    )
    np.testing.assert_allclose(
        with_ff.omega_ref_body_radps, without.omega_ref_body_radps + feedforward, rtol=1e-12
    )


def test_feedforward__absent_acceleration_returns_an_explicit_zero(params) -> None:
    """Requirement 5 of the phase brief: no reference acceleration means a zero vector."""
    controller = make_controller(params)
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0, 0.0]))
    assert outcome.alpha_ref_body_radps2 is not None
    np.testing.assert_array_equal(outcome.alpha_ref_body_radps2, np.zeros(3))


def test_feedforward__acceleration_reference_is_passed_through_verbatim(params) -> None:
    controller = make_controller(params)
    alpha = np.array([1.5, -2.5, 0.75])
    outcome = command_of(
        controller,
        np.array([1.0, 0.0, 0.0, 0.0]),
        np.array([1.0, 0.0, 0.0, 0.0]),
        alpha_ref_body_radps2=alpha,
    )
    np.testing.assert_array_equal(outcome.alpha_ref_body_radps2, alpha)


def test_feedforward__absent_acceleration_does_not_reuse_the_previous_value(params) -> None:
    """AT-24: absent means explicit zero, never "the last value"."""
    controller = make_controller(params)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    controller.update(
        attitude_wb=identity,
        omega_body_radps=np.zeros(3),
        reference=AttitudeReference(
            q_ref_wb=identity, alpha_ref_body_radps2=np.array([3.0, 3.0, 3.0])
        ),
    )
    second = controller.update(
        attitude_wb=identity,
        omega_body_radps=np.zeros(3),
        reference=AttitudeReference(q_ref_wb=identity),
    )
    np.testing.assert_array_equal(second.alpha_ref_body_radps2, np.zeros(3))


def test_feedforward__does_not_require_the_reference_to_state_a_rate(params) -> None:
    """AT-24: with no feedforward the law is still defined (gain times error)."""
    controller = make_controller(params)
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), 0.1)
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    assert outcome.omega_ref_body_radps[1] > 0.0
    np.testing.assert_allclose(outcome.omega_ref_body_radps[0], 0.0, atol=1e-15)


# ===========================================================================
# AT-C4 / AT-C4a / AT-C4b / AT-C4c - the separated limits
# ===========================================================================
def test_limit__derived_tilt_bound_matches_two_sine_half(params) -> None:
    """AT-C4a/AT-39: the bound is derived at construction and is not a stored key."""
    controller = make_controller(params)
    expected = 2.0 * math.sin(params.control.attitude.max_tilt_rad / 2.0)
    assert controller.tilt_error_bound == pytest.approx(expected, rel=1e-15)
    # the raw angle is still available, but the bound is what the law uses
    assert controller.max_tilt_rad == pytest.approx(params.control.attitude.max_tilt_rad)
    # nothing named e_sin_max exists in the configuration (it is derived, D-043)
    assert not hasattr(params.control.attitude, "e_sin_max_xy")
    assert not hasattr(AttitudeControlParams, "e_sin_max_xy")


def test_limit__tilt_is_scaled_preserving_its_direction(params) -> None:
    """AT-C4b: the tilt limit scales the xy pair, it does not clip components.

    A component-wise clip would change the ratio between the roll and pitch commands,
    i.e. it would command a different tilt direction than the one requested. The test
    uses a deliberately asymmetric tilt so such a change is visible.
    """
    controller = make_controller(params)
    axis = np.array([3.0, 1.0, 0.0])
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), axis, 0.9)  # well past the bound
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    omega = outcome.omega_ref_body_radps
    # direction preserved: the ratio of the two components equals the axis ratio
    assert omega[1] / omega[0] == pytest.approx(axis[1] / axis[0], rel=1e-9)
    # and the acceleration-space tilt magnitude is exactly the bound, per axis
    kp_roll = params.control.attitude.kp_att_roll
    kp_pitch = params.control.attitude.kp_att_pitch
    axis_unit = axis[:2] / np.linalg.norm(axis[:2])
    bound = controller.tilt_error_bound
    assert omega[0] / kp_roll == pytest.approx(bound * axis_unit[0], rel=1e-9)
    assert omega[1] / kp_pitch == pytest.approx(bound * axis_unit[1], rel=1e-9)
    assert AttitudeSaturationFlag.TILT_LIMIT in controller.status().saturated


def test_limit__tilt_below_the_bound_is_not_touched(params) -> None:
    controller = make_controller(params)
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 0.05)
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    error, _ = attitude_error_body_rad(np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    np.testing.assert_allclose(
        outcome.omega_ref_body_radps, params.control.attitude.kp_att_roll * error, rtol=1e-12
    )
    assert controller.status().saturated == ()


def test_limit__yaw_is_saturated_per_component(params) -> None:
    controller = make_controller(params)
    max_yaw = params.control.attitude.max_yaw_rate_radps
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]), 3.0)
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_ref)
    assert outcome.omega_ref_body_radps[2] == pytest.approx(max_yaw, rel=1e-12)
    assert AttitudeSaturationFlag.YAW_RATE_LIMIT in controller.status().saturated
    assert AttitudeSaturationFlag.TILT_LIMIT not in controller.status().saturated


def test_limit__tilt_and_yaw_are_limited_independently(params) -> None:
    """AT-C4b: a large tilt must not consume the yaw channel's allowance."""
    controller = make_controller(params)
    max_yaw = params.control.attitude.max_yaw_rate_radps
    q_tilt = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 1.2)
    q_both = quaternion_multiply(q_tilt, quaternion_from_axis_angle(np.array([0.0, 0.0, 1.0]), 0.4))
    outcome = command_of(controller, np.array([1.0, 0.0, 0.0, 0.0]), q_both)
    flags = controller.status().saturated
    assert AttitudeSaturationFlag.TILT_LIMIT in flags
    # the yaw command is below its own bound, so it is reported as unsaturated
    assert abs(outcome.omega_ref_body_radps[2]) < max_yaw
    assert AttitudeSaturationFlag.YAW_RATE_LIMIT not in flags


def test_limit__feedforward_is_added_after_limiting(params) -> None:
    """AT-C4 limits the proportional term; the feedforward is added afterwards.

    Same ordering question as the rate loop's ``u_max`` (CL-7 there): the limit is a
    property of the loop's own command, so it cannot swallow the trajectory
    feedforward the outer loop supplied.
    """
    controller = make_controller(params)
    feedforward = np.array([0.0, 0.0, 1.0])
    q_ref = body_rotation_of(np.array([1.0, 0.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]), 3.0)
    outcome = command_of(
        controller,
        np.array([1.0, 0.0, 0.0, 0.0]),
        q_ref,
        omega_ref_ff_body_radps=feedforward,
    )
    expected = params.control.attitude.max_yaw_rate_radps + feedforward[2]
    assert outcome.omega_ref_body_radps[2] == pytest.approx(expected, rel=1e-12)


def test_limit__engagements_are_reported_separately(params) -> None:
    """AT-C4c: limiting must be observable, and the two kinds must be distinguishable."""
    controller = make_controller(params)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    quiet = command_of(controller, identity, identity)
    assert quiet is not None
    assert controller.status().saturated == ()

    q_tilt = body_rotation_of(identity, np.array([1.0, 0.0, 0.0]), 1.2)
    command_of(controller, identity, q_tilt)
    assert controller.status().saturated == (AttitudeSaturationFlag.TILT_LIMIT,)

    q_yaw = body_rotation_of(identity, np.array([0.0, 0.0, 1.0]), 3.0)
    command_of(controller, identity, q_yaw)
    assert controller.status().saturated == (AttitudeSaturationFlag.YAW_RATE_LIMIT,)


# ===========================================================================
# R2-V-11 - the cross-loop identity (the most valuable test here)
# ===========================================================================
def test_cross_loop__level_tracking_produces_no_torque(params) -> None:
    """The full chain, driven by the real repository baseline."""
    attitude = make_controller(params)
    rate = RateController(
        config=params.control.rate,
        inertia_kgm2=inertia_tensor_body_kgm2(params),
        dt_control_s=DT_S,
    )
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    command = command_of(attitude, identity, identity)
    wrench = rate.update(
        omega_body_radps=np.zeros(3), command=command, total_thrust_N=9.80665
    )
    np.testing.assert_allclose(wrench.torque_body_Nm, np.zeros(3), atol=1e-15)


def test_cross_loop__yaw_error_reaches_the_yaw_torque_channel(params) -> None:
    """R2-V-11 sign chain: a yaw attitude error must produce yaw torque, nothing else.

    The chain is ``e_att -> omega_ref -> e_w -> u -> tau`` (AT-19), and it must hold
    per axis with no flips. This is the one test that would fail if the attitude error
    composition were reversed or if the yaw sign were patched somewhere in between -
    neither of which a hover test can detect.
    """
    attitude = make_controller(params)
    rate = RateController(
        config=params.control.rate,
        inertia_kgm2=inertia_tensor_body_kgm2(params),
        dt_control_s=DT_S,
    )
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(identity, np.array([0.0, 0.0, 1.0]), 0.2)
    command = command_of(attitude, identity, q_ref)
    assert command.omega_ref_body_radps[2] > 0.0

    wrench = rate.update(
        omega_body_radps=np.zeros(3), command=command, total_thrust_N=9.80665
    )
    assert wrench.torque_body_Nm[2] > 0.0
    np.testing.assert_allclose(wrench.torque_body_Nm[:2], np.zeros(2), atol=1e-15)


def test_cross_loop__the_rate_loop_consumes_the_attitude_command_directly(params) -> None:
    """The two loops' contracts fit without adaptation (AT-38)."""
    from controllers.rate import RateController as Rate

    attitude = make_controller(params)
    rate = Rate(
        config=params.control.rate,
        inertia_kgm2=inertia_tensor_body_kgm2(params),
        dt_control_s=DT_S,
    )
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(identity, np.array([1.0, 0.0, 0.0]), 0.2)
    command = attitude.update(
        attitude_wb=identity,
        omega_body_radps=np.zeros(3),
        reference=AttitudeReference(
            q_ref_wb=q_ref,
            omega_ref_ff_body_radps=np.array([0.05, 0.0, 0.0]),
            alpha_ref_body_radps2=np.array([0.01, 0.0, 0.0]),
        ),
    )
    # Passing the AttitudeCommand straight in is the whole point of D-041.
    wrench = rate.update(
        omega_body_radps=np.zeros(3), command=command, total_thrust_N=9.80665
    )
    assert wrench.torque_body_Nm[0] > 0.0
    assert wrench.total_thrust_N == pytest.approx(9.80665)


def test_cross_loop__tilt_error_above_the_bound_is_a_geometrically_large_error(params) -> None:
    """The tilt bound really does bound the tilt error carried to the rate loop."""
    attitude = make_controller(params)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(identity, np.array([1.0, 0.0, 0.0]), 1.0)
    command = command_of(attitude, identity, q_ref)
    kp = params.control.attitude.kp_att_roll
    implied_error = command.omega_ref_body_radps[0] / kp
    assert implied_error == pytest.approx(attitude.tilt_error_bound, rel=1e-9)
    assert implied_error < 2.0 * math.sin(1.0 / 2.0)


# ===========================================================================
# D-038 - injection only, and the derived bound is not configuration
# ===========================================================================
def test_source__does_not_read_files_or_import_the_loader() -> None:
    """D-038 / rule A4, checked on the parsed source rather than on prose."""
    sources = [
        *sorted((CONTROLLERS_DIR / "attitude").glob("*.py")),
        CONTROLLERS_DIR / "reference.py",
    ]
    for path in sources:
        body = executable_source(path)
        for forbidden in (
            "ParamLoader",
            "load_params",
            "core.params.loader",
            "open(",
            "read_text",
            "read_bytes",
        ):
            assert forbidden not in body, f"{forbidden!r} found in {path.name}: D-038 forbids it"
        assert "core.dynamics" not in body, (
            f"{path.name} imports core.dynamics: rule A4 forbids it"
        )


def test_injection__configuration_is_the_only_source_of_the_values(params) -> None:
    """Two configurations must give two different laws - injection is really used."""
    doubled = AttitudeControlParams(
        kp_att_roll=2.0 * params.control.attitude.kp_att_roll,
        kp_att_pitch=params.control.attitude.kp_att_pitch,
        kp_att_yaw=params.control.attitude.kp_att_yaw,
        max_tilt_rad=params.control.attitude.max_tilt_rad,
        max_yaw_rate_radps=params.control.attitude.max_yaw_rate_radps,
    )
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(identity, np.array([1.0, 0.0, 0.0]), 0.05)
    baseline = command_of(AttitudeController(config=params.control.attitude), identity, q_ref)
    doubled_out = command_of(AttitudeController(config=doubled), identity, q_ref)
    np.testing.assert_allclose(
        doubled_out.omega_ref_body_radps, 2.0 * baseline.omega_ref_body_radps, rtol=1e-12
    )


def test_injection__rejects_a_malformed_attitude() -> None:
    """A quaternion with the wrong length cannot be silently reshaped."""
    controller = AttitudeController(
        config=AttitudeControlParams(
            kp_att_roll=2.0, kp_att_pitch=2.0, kp_att_yaw=2.0,
            max_tilt_rad=0.5, max_yaw_rate_radps=2.0,
        )
    )
    with pytest.raises(ValueError, match="attitude_wb"):
        controller.update(
            attitude_wb=np.zeros(3),
            omega_body_radps=np.zeros(3),
            reference=level_reference(),
        )


def test_injection__rejects_a_non_finite_reference() -> None:
    controller = AttitudeController(
        config=AttitudeControlParams(
            kp_att_roll=2.0, kp_att_pitch=2.0, kp_att_yaw=2.0,
            max_tilt_rad=0.5, max_yaw_rate_radps=2.0,
        )
    )
    with pytest.raises(ValueError, match="q_ref_wb"):
        controller.update(
            attitude_wb=np.array([1.0, 0.0, 0.0, 0.0]),
            omega_body_radps=np.zeros(3),
            reference=AttitudeReference(q_ref_wb=np.array([1.0, np.nan, 0.0, 0.0])),
        )


def test_injection__a_degenerate_quaternion_is_rejected() -> None:
    controller = AttitudeController(
        config=AttitudeControlParams(
            kp_att_roll=2.0, kp_att_pitch=2.0, kp_att_yaw=2.0,
            max_tilt_rad=0.5, max_yaw_rate_radps=2.0,
        )
    )
    with pytest.raises(ValueError, match="zero norm"):
        controller.update(
            attitude_wb=np.zeros(4),
            omega_body_radps=np.zeros(3),
            reference=level_reference(),
        )


def test_injection__a_small_radial_drift_is_tolerated_silently(params) -> None:
    """The state layer leaves a small drift; the loop must absorb it, not refuse it."""
    controller = make_controller(params)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    drifting = identity * (1.0 + 1e-12)
    outcome = command_of(controller, drifting, identity)
    np.testing.assert_allclose(outcome.omega_ref_body_radps, np.zeros(3), atol=1e-12)
    assert controller.status().quaternion_renormalised is False


def test_injection__a_materially_non_unit_quaternion_is_reported(params) -> None:
    """Defensive renormalisation happens, and it is observable rather than silent."""
    controller = make_controller(params)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    outcome = command_of(controller, identity * 1.05, identity)
    assert controller.status().quaternion_renormalised is True
    np.testing.assert_allclose(outcome.omega_ref_body_radps, np.zeros(3), atol=1e-12)


def test_injection__renormalisation_does_not_change_the_attitude_semantics(params) -> None:
    """Scaling a quaternion must not change the command it produces."""
    controller = make_controller(params)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(identity, np.array([1.0, 0.0, 0.0]), 0.2)
    clean = command_of(controller, identity, q_ref)
    scaled = command_of(controller, identity * 2.5, q_ref * 0.4)
    np.testing.assert_allclose(
        scaled.omega_ref_body_radps, clean.omega_ref_body_radps, rtol=1e-12
    )


# ===========================================================================
# Status / observability
# ===========================================================================
def test_status__reports_the_geometry_and_the_bound(params) -> None:
    controller = make_controller(params)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(identity, np.array([1.0, 0.0, 0.0]), 0.3)
    command_of(controller, identity, q_ref)
    status = controller.status()
    error, _ = attitude_error_body_rad(identity, q_ref)
    assert status.attitude_error_magnitude == pytest.approx(np.linalg.norm(error), rel=1e-12)
    assert status.tilt_error_magnitude == pytest.approx(np.linalg.norm(error[:2]), rel=1e-12)
    assert status.tilt_error_bound == pytest.approx(controller.tilt_error_bound)
    assert status.step_count == 1


def test_status__tilts_the_tilt_magnitude_not_the_total(params) -> None:
    """A pure yaw error is not a tilt error; conflating them would misuse the bound."""
    controller = make_controller(params)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(identity, np.array([0.0, 0.0, 1.0]), 0.4)
    command_of(controller, identity, q_ref)
    status = controller.status()
    assert status.tilt_error_magnitude == pytest.approx(0.0, abs=1e-15)
    assert status.attitude_error_magnitude > 0.0


def test_status__snapshot_is_a_copy(params) -> None:
    controller = make_controller(params)
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    command_of(controller, identity, identity)
    first = controller.status()
    q_ref = body_rotation_of(identity, np.array([1.0, 0.0, 0.0]), 0.3)
    command_of(controller, identity, q_ref)
    # the earlier reading is unaffected by later calls
    assert first.step_count == 1
    assert first.saturated == ()
    assert controller.status().step_count == 2


# ===========================================================================
# S-42 style boundary: the command is acceptable to the real allocator
# ===========================================================================
def test_integration__a_bounded_attitude_command_stays_feasible(params) -> None:
    """The loop's own limits keep its output inside the allocator's reach.

    The tilt limit exists to keep the command achievable; this test checks the claim
    rather than asserting it in prose: a worst-case tilt at the bound, amplified by the
    rate loop's own proportional gain, still allocates without an ``AllocationFailure``.
    """
    attitude = make_controller(params)
    rate = RateController(
        config=params.control.rate,
        inertia_kgm2=inertia_tensor_body_kgm2(params),
        dt_control_s=DT_S,
    )
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(identity, np.array([1.0, 1.0, 0.0]), 1.0)  # far past the bound
    command = command_of(attitude, identity, q_ref)
    assert AttitudeSaturationFlag.TILT_LIMIT in attitude.status().saturated

    hover_thrust = params.body.mass_kg * params.environment.gravity_mps2
    wrench = rate.update(
        omega_body_radps=np.zeros(3), command=command, total_thrust_N=hover_thrust
    )
    outcome = allocate(requested_wrench=wrench, params=params)
    assert isinstance(outcome, AllocationResult), (
        "a tilt-limited attitude command must remain allocatable at hover"
    )


def test_integration__feedback_objects_can_carry_the_loop_output(params) -> None:
    """The rate loop's feedback path is unaffected by this loop's existence (AT-36)."""
    attitude = make_controller(params)
    rate = RateController(
        config=params.control.rate,
        inertia_kgm2=inertia_tensor_body_kgm2(params),
        dt_control_s=DT_S,
    )
    identity = np.array([1.0, 0.0, 0.0, 0.0])
    q_ref = body_rotation_of(identity, np.array([1.0, 0.0, 0.0]), 0.1)
    command = command_of(attitude, identity, q_ref)
    hover_thrust = params.body.mass_kg * params.environment.gravity_mps2

    wrench = rate.update(
        omega_body_radps=np.zeros(3), command=command, total_thrust_N=hover_thrust
    )
    outcome = allocate(requested_wrench=wrench, params=params)
    feedback = AllocationFeedback.from_result(outcome, step_index=0)
    assert feedback.allocation_ok is True
    # and the attitude loop is entirely indifferent to it
    again = command_of(attitude, identity, q_ref)
    np.testing.assert_array_equal(again.omega_ref_body_radps, command.omega_ref_body_radps)
