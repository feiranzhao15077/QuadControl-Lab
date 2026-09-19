"""Unit tests for the quaternion / rotation utilities.

MATHEMATICAL BASIS (math first, then test, then code - D-006)
------------------------------------------------------------
All formulas come from ``docs/theory/coordinate_convention.md``:

* C-5/C-6  rotation matrix direction: v_w = R_wb v_b, R_bw = R_wb^T
* C-7/C-8  orthogonality and det(R) = +1                  (M-01, M-02)
* C-9      explicit R(q) for q = [w, x, y, z]
* C-10     skew-symmetric matrix
* C-14     Hamilton product
* C-17     composition: R(q1 (x) q2) = R(q1) R(q2)        (M-04)
* C-18     q (x) [0, v] (x) q* equals R(q) v
* C-19     attitude kinematics qdot = 0.5 q (x) [0, w_b]   (M-06, M-10)
* C-23     Euler ZYX intrinsic, R_wb = Rz(psi) Ry(theta) Rx(phi)  (M-07)
* §8       sign table: +roll right wing down, +pitch nose down, +yaw nose left (M-08)

These are the frozen conventions. A failure here means the whole platform's
attitude stack is wrong, so the tolerances are deliberately tight (1e-12 for pure
algebraic identities, looser only where finite differences are involved).
"""

from __future__ import annotations

import numpy as np
import pytest

from core.state import (
    QuaternionError,
    euler_zyx_from_quaternion,
    quaternion_conjugate,
    quaternion_derivative,
    quaternion_from_euler_zyx,
    quaternion_inverse,
    quaternion_multiply,
    quaternion_norm,
    rotate_body_to_world,
    rotate_world_to_body,
    rotation_from_quaternion,
    skew_symmetric,
)

pytestmark = pytest.mark.unit

RNG = np.random.default_rng(20240919)
TIGHT = 1e-12
IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def random_unit_quaternion(count: int = 1) -> np.ndarray:
    q = RNG.normal(size=(count, 4))
    return q / np.linalg.norm(q, axis=1, keepdims=True)


def random_vector(scale: float = 1.0) -> np.ndarray:
    return RNG.normal(size=3) * scale


def reference_rotation_euler(phi: float, theta: float, psi: float) -> np.ndarray:
    """Rz(psi) Ry(theta) Rx(phi) written out longhand (independent of C-9)."""
    cp, sp = np.cos(phi), np.sin(phi)
    ct, st = np.cos(theta), np.sin(theta)
    cy, sy = np.cos(psi), np.sin(psi)
    rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]], dtype=float)
    ry = np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]], dtype=float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


# ---------------------------------------------------------------------------
# C-9 / C-7 / C-8 : the rotation matrix
# ---------------------------------------------------------------------------
def test_rotation_from_quaternion__random_unit_quaternions__is_orthogonal() -> None:
    for q in random_unit_quaternion(500):
        rotation = rotation_from_quaternion(q)
        assert np.linalg.norm(rotation.T @ rotation - np.eye(3)) < TIGHT


def test_rotation_from_quaternion__random_unit_quaternions__has_unit_determinant() -> None:
    for q in random_unit_quaternion(500):
        assert abs(np.linalg.det(rotation_from_quaternion(q)) - 1.0) < TIGHT


def test_rotation_from_quaternion__identity_quaternion__is_identity_matrix() -> None:
    assert np.allclose(rotation_from_quaternion(IDENTITY), np.eye(3), atol=TIGHT)


def test_rotation_from_quaternion__negated_quaternion__gives_the_same_rotation() -> None:
    # q and -q are the same attitude (double cover).
    for q in random_unit_quaternion(100):
        assert np.allclose(rotation_from_quaternion(q), rotation_from_quaternion(-q), atol=TIGHT)


def test_rotation_from_quaternion__non_unit_input__raises_instead_of_rescaling() -> None:
    # Silently renormalising here would hide quaternion drift from the caller,
    # which the validation plan explicitly requires us to monitor (M-06).
    with pytest.raises(QuaternionError):
        rotation_from_quaternion(np.array([2.0, 0.0, 0.0, 0.0]))


def test_rotation_from_quaternion__non_finite_input__raises() -> None:
    with pytest.raises(QuaternionError):
        rotation_from_quaternion(np.array([np.nan, 0.0, 0.0, 0.0]))


# ---------------------------------------------------------------------------
# C-14 / C-16 / C-17 : quaternion algebra
# ---------------------------------------------------------------------------
def test_quaternion_multiply__identity__is_neutral() -> None:
    for q in random_unit_quaternion(50):
        assert np.allclose(quaternion_multiply(IDENTITY, q), q, atol=TIGHT)
        assert np.allclose(quaternion_multiply(q, IDENTITY), q, atol=TIGHT)


def test_quaternion_multiply__conjugate__is_the_inverse() -> None:
    for q in random_unit_quaternion(100):
        assert np.allclose(quaternion_multiply(q, quaternion_conjugate(q)), IDENTITY, atol=TIGHT)
        assert np.allclose(quaternion_multiply(quaternion_conjugate(q), q), IDENTITY, atol=TIGHT)


def test_quaternion_inverse__unit_quaternion__equals_the_conjugate() -> None:
    for q in random_unit_quaternion(50):
        assert np.allclose(quaternion_inverse(q), quaternion_conjugate(q), atol=TIGHT)


def test_quaternion_multiply__composite_rotation__matches_matrix_product() -> None:
    # C-17: R(q1 (x) q2) = R(q1) R(q2). A swapped order would fail here.
    for a, b in zip(random_unit_quaternion(200), random_unit_quaternion(200), strict=True):
        composed = rotation_from_quaternion(quaternion_multiply(a, b))
        product = rotation_from_quaternion(a) @ rotation_from_quaternion(b)
        assert np.linalg.norm(composed - product) < TIGHT


def test_quaternion_multiply__subindex_cancellation__follows_wb_times_bc() -> None:
    # q_wc = q_wb (x) q_bc must equal the product in that order, not the reverse.
    q_wb, q_bc = random_unit_quaternion(1)[0], random_unit_quaternion(1)[0]
    expected = rotation_from_quaternion(q_wb) @ rotation_from_quaternion(q_bc)
    assert np.allclose(
        rotation_from_quaternion(quaternion_multiply(q_wb, q_bc)), expected, atol=TIGHT
    )
    assert not np.allclose(
        rotation_from_quaternion(quaternion_multiply(q_bc, q_wb)), expected, atol=1e-6
    )


# ---------------------------------------------------------------------------
# C-5 / C-6 / C-18 : rotating vectors
# ---------------------------------------------------------------------------
def test_rotate_body_to_world__matches_matrix_form() -> None:
    for q in random_unit_quaternion(200):
        v_b = random_vector()
        assert np.allclose(
            rotate_body_to_world(q, v_b), rotation_from_quaternion(q) @ v_b, atol=TIGHT
        )


def test_rotate_world_to_body__is_the_inverse_of_body_to_world() -> None:
    for q in random_unit_quaternion(200):
        v_w = random_vector()
        round_trip = rotate_body_to_world(q, rotate_world_to_body(q, v_w))
        assert np.linalg.norm(round_trip - v_w) < TIGHT


def test_rotate_body_to_world__preserves_length() -> None:
    for q in random_unit_quaternion(100):
        v_b = random_vector(5.0)
        assert np.isclose(
            np.linalg.norm(rotate_body_to_world(q, v_b)), np.linalg.norm(v_b), atol=TIGHT
        )


# ---------------------------------------------------------------------------
# C-19 / C-10 : kinematics and the skew matrix
# ---------------------------------------------------------------------------
def test_skew_symmetric__action__equals_the_cross_product() -> None:
    for _ in range(100):
        u, v = random_vector(), random_vector()
        assert np.allclose(skew_symmetric(u) @ v, np.cross(u, v), atol=TIGHT)


def test_skew_symmetric__is_antisymmetric() -> None:
    for _ in range(50):
        u = random_vector()
        assert np.allclose(skew_symmetric(u).T, -skew_symmetric(u), atol=TIGHT)


def test_quaternion_derivative__matches_numerical_matrix_derivative() -> None:
    # C-19 with C-20: qdot = 0.5 q (x) [0, w_b]  <=>  Rdot = R [w_b]x  (M-10)
    step = 1e-7
    for q in random_unit_quaternion(100):
        omega_b = random_vector(1.5)
        q_dot = quaternion_derivative(q, omega_b)
        numeric = (
            rotation_from_quaternion(q + step * q_dot) - rotation_from_quaternion(q - step * q_dot)
        ) / (2.0 * step)
        analytic = rotation_from_quaternion(q) @ skew_symmetric(omega_b)
        assert np.linalg.norm(numeric - analytic) < 1e-6


def test_quaternion_derivative__pure_roll__rotates_about_body_x() -> None:
    # Sanity on the frozen sign: +p about +x_b moves y_b toward +z_b.
    omega_b = np.array([1.0, 0.0, 0.0])
    q_dot = quaternion_derivative(IDENTITY, omega_b)
    # q = [1,0,0,0] -> derivative = 0.5 * [0, 1, 0, 0]
    assert np.allclose(q_dot, np.array([0.0, 0.5, 0.0, 0.0]), atol=TIGHT)


# ---------------------------------------------------------------------------
# C-23 : Euler ZYX
# ---------------------------------------------------------------------------
def test_quaternion_from_euler_zyx__matches_longhand_zyx_product() -> None:
    for _ in range(300):
        phi, theta, psi = RNG.uniform(-1.4, 1.4, size=3)
        q = quaternion_from_euler_zyx(phi, theta, psi)
        assert (
            np.linalg.norm(rotation_from_quaternion(q) - reference_rotation_euler(phi, theta, psi))
            < TIGHT
        )


def test_euler_zyx_from_quaternion__round_trips_outside_the_singularity() -> None:
    for _ in range(300):
        phi, theta, psi = RNG.uniform(-1.4, 1.4, size=3)
        recovered = euler_zyx_from_quaternion(quaternion_from_euler_zyx(phi, theta, psi))
        assert np.allclose(recovered, (phi, theta, psi), atol=1e-12)


def test_euler_zyx_from_quaternion__identity__is_all_zero() -> None:
    phi, theta, psi = euler_zyx_from_quaternion(IDENTITY)
    assert np.allclose((phi, theta, psi), 0.0, atol=TIGHT)


def test_quaternion_norm__random_quaternion__reports_the_euclidean_norm() -> None:
    q = np.array([1.0, 2.0, 3.0, 4.0])
    assert np.isclose(quaternion_norm(q), np.sqrt(30.0), atol=TIGHT)


# ---------------------------------------------------------------------------
# §8 sign table - the physical meaning of a positive angle
# ---------------------------------------------------------------------------
def test_sign_convention__positive_roll__lifts_left_wing_so_right_wing_sinks() -> None:
    epsilon = 0.15
    rotation = rotation_from_quaternion(quaternion_from_euler_zyx(epsilon, 0.0, 0.0))
    left_axis_world = rotation @ np.array([0.0, 1.0, 0.0])
    assert left_axis_world[2] > 0.0


def test_sign_convention__positive_pitch__points_the_nose_down() -> None:
    epsilon = 0.15
    rotation = rotation_from_quaternion(quaternion_from_euler_zyx(0.0, epsilon, 0.0))
    forward_axis_world = rotation @ np.array([1.0, 0.0, 0.0])
    assert forward_axis_world[2] < 0.0


def test_sign_convention__positive_yaw__turns_east_towards_north() -> None:
    epsilon = 0.15
    rotation = rotation_from_quaternion(quaternion_from_euler_zyx(0.0, 0.0, epsilon))
    forward_axis_world = rotation @ np.array([1.0, 0.0, 0.0])
    assert forward_axis_world[1] > 0.0


def test_sign_convention__thrust_axis__is_the_third_column_of_r_wb() -> None:
    # D-4: R_wb[:, 2] is z_b expressed in the world frame, the thrust direction.
    for _ in range(50):
        phi, theta, psi = RNG.uniform(-1.2, 1.2, size=3)
        rotation = rotation_from_quaternion(quaternion_from_euler_zyx(phi, theta, psi))
        assert np.allclose(rotation[:, 2], rotation @ np.array([0.0, 0.0, 1.0]), atol=TIGHT)
