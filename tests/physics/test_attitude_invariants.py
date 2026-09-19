"""Physics invariant tests for the attitude representation.

MATHEMATICAL BASIS (math first, then test, then code - D-006)
------------------------------------------------------------
These are the *physical / algebraic* invariants that must hold for **any** input,
not just for hand-picked examples. They are the M-series entries of
``docs/validation_plan.md``:

* M-01  R is orthogonal                       (C-7)
* M-02  det(R) = +1                           (C-8)
* M-03  quaternion -> matrix -> quaternion round trip recovers +-q
* M-04  R(q1 (x) q2) = R(q1) R(q2)            (C-14, C-17)
* M-05  R(q^-1) = R(q)^T                      (C-16)
* M-06  | ||q|| - 1 | stays bounded while integrating C-19, and renormalisation
        keeps the error at machine level
* M-11  omega_w = R_wb omega_b and Rdot = [omega_w]x R  (C-21, C-22)
* M-13  body <-> world transforms round trip exactly (C-5, C-6)
* S-41  the quaternion norm stays bounded over a long integration

The integrator used below is a **test-local RK4 reference**, deliberately NOT the
platform integrator: ``simulation/integrator/`` is out of Phase 2 scope, and these
tests must verify the *kinematics*, not the integrator module.
"""

from __future__ import annotations

import numpy as np
import pytest

from core.state import (
    euler_zyx_from_quaternion,
    quaternion_conjugate,
    quaternion_derivative,
    quaternion_from_rotation,
    quaternion_multiply,
    rotate_body_to_world,
    rotate_world_to_body,
    rotation_from_quaternion,
    skew_symmetric,
)

pytestmark = pytest.mark.physics

RNG = np.random.default_rng(11)
TIGHT = 1e-12
IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def random_unit_quaternion(count: int = 1) -> np.ndarray:
    q = RNG.normal(size=(count, 4))
    return q / np.linalg.norm(q, axis=1, keepdims=True)


def rk4_step_reference(q: np.ndarray, omega_b: np.ndarray, dt: float) -> np.ndarray:
    """One RK4 step of qdot = 0.5 q (x) [0, omega_b] (test-local reference)."""
    k1 = quaternion_derivative(q, omega_b)
    k2 = quaternion_derivative(q + 0.5 * dt * k1, omega_b)
    k3 = quaternion_derivative(q + 0.5 * dt * k2, omega_b)
    k4 = quaternion_derivative(q + dt * k3, omega_b)
    return q + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


# ---------------------------------------------------------------------------
# M-01 / M-02 : SO(3) membership over many random attitudes
# ---------------------------------------------------------------------------
def test_invariant_m01__orthogonality__holds_for_random_attitudes() -> None:
    worst = 0.0
    for q in random_unit_quaternion(2000):
        rotation = rotation_from_quaternion(q)
        worst = max(worst, float(np.linalg.norm(rotation.T @ rotation - np.eye(3))))
    assert worst < 1e-12


def test_invariant_m02__unit_determinant__holds_for_random_attitudes() -> None:
    worst = 0.0
    for q in random_unit_quaternion(2000):
        worst = max(worst, abs(float(np.linalg.det(rotation_from_quaternion(q))) - 1.0))
    assert worst < 1e-12


# ---------------------------------------------------------------------------
# M-03 / M-05 : round trips and inverses
# ---------------------------------------------------------------------------
def test_invariant_m03__matrix_quaternion_round_trip__recovers_the_attitude() -> None:
    for q in random_unit_quaternion(1000):
        recovered = quaternion_from_rotation(rotation_from_quaternion(q))
        same = np.allclose(recovered, q, atol=1e-10)
        flipped = np.allclose(recovered, -q, atol=1e-10)
        assert same or flipped, f"round trip lost the attitude for q={q}"


def test_invariant_m05__inverse_rotation__is_the_transpose() -> None:
    for q in random_unit_quaternion(500):
        assert np.allclose(
            rotation_from_quaternion(quaternion_conjugate(q)),
            rotation_from_quaternion(q).T,
            atol=TIGHT,
        )


def test_invariant_m04__composite_attitude__equals_composite_matrix() -> None:
    worst = 0.0
    for a, b in zip(random_unit_quaternion(1000), random_unit_quaternion(1000), strict=True):
        worst = max(
            worst,
            float(
                np.linalg.norm(
                    rotation_from_quaternion(quaternion_multiply(a, b))
                    - rotation_from_quaternion(a) @ rotation_from_quaternion(b)
                )
            ),
        )
    assert worst < 1e-12


# ---------------------------------------------------------------------------
# M-13 : transform round trips
# ---------------------------------------------------------------------------
def test_invariant_m13__world_body_round_trip__is_exact() -> None:
    worst = 0.0
    for q in random_unit_quaternion(1000):
        v_w = RNG.normal(size=3) * 10.0
        worst = max(
            worst,
            float(np.linalg.norm(rotate_body_to_world(q, rotate_world_to_body(q, v_w)) - v_w)),
        )
    assert worst < 1e-12


def test_invariant_m13__s5_s6_consistency__shares_one_attitude() -> None:
    # v_b = R^T v and omega_w = R omega_b must be built from the SAME R.
    for q in random_unit_quaternion(200):
        rotation = rotation_from_quaternion(q)
        v_w = RNG.normal(size=3)
        omega_b = RNG.normal(size=3)
        assert np.allclose(rotation @ (rotation.T @ v_w), v_w, atol=TIGHT)
        assert np.allclose(rotation.T @ (rotation @ omega_b), omega_b, atol=TIGHT)


# ---------------------------------------------------------------------------
# M-11 : the two forms of attitude kinematics
# ---------------------------------------------------------------------------
def test_invariant_m11__body_and_world_rate_forms__agree() -> None:
    step = 1e-7
    for q in random_unit_quaternion(200):
        omega_b = RNG.normal(size=3) * 1.5
        rotation = rotation_from_quaternion(q)
        omega_w = rotation @ omega_b
        q_dot = quaternion_derivative(q, omega_b)
        numeric = (
            rotation_from_quaternion(q + step * q_dot) - rotation_from_quaternion(q - step * q_dot)
        ) / (2.0 * step)
        assert np.linalg.norm(numeric - skew_symmetric(omega_w) @ rotation) < 1e-6


def test_invariant_m11__body_rate_form__is_the_world_form_pulled_back() -> None:
    # R [omega_b]x R^T = [omega_w]x  <=>  omega_w = R omega_b
    for q in random_unit_quaternion(100):
        rotation = rotation_from_quaternion(q)
        omega_b = RNG.normal(size=3)
        omega_w = rotation @ omega_b
        assert np.allclose(
            rotation @ skew_symmetric(omega_b) @ rotation.T,
            skew_symmetric(omega_w),
            atol=1e-12,
        )


# ---------------------------------------------------------------------------
# M-06 / S-41 : norm drift under integration
# ---------------------------------------------------------------------------
def test_invariant_m06__renormalised_integration__keeps_unit_norm() -> None:
    dt = 1e-3
    steps = 5000
    omega_b = np.array([0.7, -0.4, 1.1])
    q = random_unit_quaternion(1)[0]
    worst = 0.0
    for _ in range(steps):
        q = rk4_step_reference(q, omega_b, dt)
        q = q / np.linalg.norm(q)
        worst = max(worst, abs(float(np.linalg.norm(q)) - 1.0))
    assert worst < 1e-14


def test_invariant_s41__unrenormalised_integration__drift_stays_small_and_slow() -> None:
    # Without renormalisation the radial drift must remain O(dt) small - if it
    # exploded, the renormalisation policy would be masking a real problem.
    dt = 1e-3
    q = random_unit_quaternion(1)[0]
    omega_b = np.array([0.3, 0.2, -0.5])
    for _ in range(5000):
        q = rk4_step_reference(q, omega_b, dt)
    assert abs(float(np.linalg.norm(q)) - 1.0) < 1e-9


def test_invariant_m06__free_rotation__conserves_the_rotation_axis() -> None:
    # A constant body rate rotates the body about a fixed body axis: the angle
    # from the identity must grow linearly, confirming the kinematics sign.
    dt = 1e-4
    omega_b = np.array([0.0, 0.0, 2.0])  # pure yaw rate, 2 rad/s
    q = IDENTITY.copy()
    horizon = 0.25
    for _ in range(int(horizon / dt)):
        q = rk4_step_reference(q, omega_b, dt)
        q = q / np.linalg.norm(q)
    _, _, psi = euler_zyx_from_quaternion(q)
    assert psi == pytest.approx(2.0 * horizon, rel=1e-9)


# ---------------------------------------------------------------------------
# Numerical equivalence of the two rotation implementations
# ---------------------------------------------------------------------------
def test_invariant__quaternion_action__equals_matrix_action() -> None:
    worst = 0.0
    for q in random_unit_quaternion(1000):
        v_b = RNG.normal(size=3)
        worst = max(
            worst,
            float(np.linalg.norm(rotate_body_to_world(q, v_b) - rotation_from_quaternion(q) @ v_b)),
        )
    assert worst < 1e-12
