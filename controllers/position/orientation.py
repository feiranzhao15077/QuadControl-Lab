"""Reference orientation from a thrust direction plus a heading (Phase 4-5).

Frozen by ``docs/control/phase4_outer_loop_design.md`` §7 (``P4-AT-1``…``P4-AT-5``),
which implements the "3D force vector + yaw angle" upstream form that
``attitude_control_interface.md`` AC-6④ points at.

WHY GRAM-SCHMIDT AND NOT EULER ANGLES
-------------------------------------
The desired body ``z`` axis is fixed by the thrust direction, which leaves exactly one
rotational degree of freedom - the heading. Building the frame by orthogonalisation
respects that directly and has no singularity at 180 degrees pitch, unlike any
yaw-pitch-roll construction. There is also a project-wide ban on Euler angles as an
internal representation (``docs/architecture.md`` §3).

WHAT THIS MODULE DOES NOT DO
----------------------------
No gains, no limits, no state, no configuration. It maps a unit vector and an angle to
a unit quaternion, and nothing else.
"""

from __future__ import annotations

import numpy as np

__all__ = [
    "build_reference_rotation",
    "quaternion_from_matrix",
    "reference_attitude_quaternion",
    "thrust_direction_from_force",
]

#: Below this, ``z_w x b_ref_w`` is treated as degenerate and the heading is used
#: instead. It is a **numerical** threshold (an implementation constant, not a design
#: parameter), and it sits far below any physically meaningful tilt.
_TILT_DEGENERACY_EPSILON = 1e-12


def thrust_direction_from_force(force_world_N: np.ndarray, *, epsilon_N: float) -> np.ndarray:
    """Unit thrust direction from a required force, or ``+z_w`` when it is degenerate.

    ``P4-AT-1``: ``b_ref_w = F_req_w / ||F_req_w||``. At ``F_z <= eps_F`` the direction
    is genuinely undefined - integrating a falling vehicle with zero thrust gives no
    preferred attitude - and ``P4-ZT-3`` freezes the choice as **vertical** rather than
    "last cycle" or "current attitude":
    the first would make the reference history-dependent (breaking the purity asserted in
    ``P4-C-8``), and the second would make it depend on the current attitude, which both
    masks real attitude error and lets the vehicle drift freely while the logged error
    looks small.

    Returning ``+z_w`` keeps the reference continuous and, because the yaw angle is still
    applied, heading stays exact through the degenerate segment.
    """
    vector = np.asarray(force_world_N, dtype=float).reshape(-1)
    if vector.shape != (3,):
        raise ValueError(f"force_world_N must have shape (3,), got {vector.shape}")
    magnitude = float(np.linalg.norm(vector))
    if magnitude <= epsilon_N:
        return np.array([0.0, 0.0, 1.0], dtype=float)
    return vector / magnitude


def build_reference_rotation(thrust_direction_world: np.ndarray, yaw_ref_rad: float) -> np.ndarray:
    """``R_wb`` whose third column is the thrust direction and whose heading is ``yaw``.

    ``P4-AT-3``/``P4-AT-4``. Columns are the body axes expressed in the world frame:

        x_b = normalize( y_c x b )     where y_c = z_w x b   (b = thrust direction)
        y_b = b x x_b
        z_b = b

    so ``R @ z_b = b`` holds by construction (the thrust points where asked) and
    ``x_b`` is orthogonal to ``b`` (tilt never leaks into heading).

    DEGENERACY. ``z_w x b`` vanishes when the thrust is exactly vertical, which is the
    *common* case (hover). Then the heading itself supplies the missing direction:
    ``y_c = z_w x h_ref_w``. The result is an exactly level attitude with the heading
    reproduced precisely - not an approximation. The anti-parallel case
    (``b = -z_w``) is unreachable in this platform because ``F_z >= 0`` and the tilt
    bound keeps ``b`` inside a cone about ``+z_w`` well short of 90 degrees
    (``P4-CP-3``), so no inverted branch is implemented; the formula above simply
    continues to hold if it ever were reached.
    """
    b = np.asarray(thrust_direction_world, dtype=float).reshape(-1)
    if b.shape != (3,):
        raise ValueError(f"thrust_direction_world must have shape (3,), got {b.shape}")
    norm = float(np.linalg.norm(b))
    if norm <= 0.0:
        raise ValueError("thrust_direction_world must be non-zero")
    b = b / norm

    z_world = np.array([0.0, 0.0, 1.0], dtype=float)
    heading = np.array([np.cos(yaw_ref_rad), np.sin(yaw_ref_rad), 0.0], dtype=float)

    y_c = np.cross(z_world, b)
    if float(np.linalg.norm(y_c)) <= _TILT_DEGENERACY_EPSILON:
        # Vertical thrust: the heading picks the frame. `z_w x h` is perpendicular to
        # both, so `x_b = normalize(y_c x b)` lands exactly on `h`.
        y_c = np.cross(z_world, heading)
        if float(np.linalg.norm(y_c)) <= _TILT_DEGENERACY_EPSILON:  # pragma: no cover
            # Only reachable for a non-finite heading, which the reference types reject.
            raise ValueError("cannot build a reference frame from this heading")

    x_b = np.cross(y_c, b)
    x_b = x_b / float(np.linalg.norm(x_b))
    y_b = np.cross(b, x_b)

    rotation = np.column_stack((x_b, y_b, b))
    return rotation


def quaternion_from_matrix(rotation: np.ndarray) -> np.ndarray:
    """Scalar-first unit quaternion from a rotation matrix (``P4-AT-5``).

    Uses the **branch on the largest diagonal term** rather than
    ``w = sqrt(1 + trace) / 2``: near a 180 degree rotation the trace approaches -1 and
    the single-branch form loses most of its precision, while the branched form keeps the
    largest component well conditioned.

    The sign is pinned to ``w >= 0`` so the reference is **deterministic** - ``q`` and
    ``-q`` are the same attitude, and a log or a test needs one of them. The known hazard
    is that this flips between ``+q`` and ``-q`` at 180 degrees; it is harmless here
    because nothing ever differentiates the reference (RC-U10 forbids it), and the
    attitude loop's shortest-path handling gives the same error direction either way.
    """
    matrix = np.asarray(rotation, dtype=float)
    if matrix.shape != (3, 3):
        raise ValueError(f"rotation must have shape (3, 3), got {matrix.shape}")

    trace = float(matrix[0, 0] + matrix[1, 1] + matrix[2, 2])
    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        quaternion = np.array(
            [
                0.25 * s,
                (matrix[2, 1] - matrix[1, 2]) / s,
                (matrix[0, 2] - matrix[2, 0]) / s,
                (matrix[1, 0] - matrix[0, 1]) / s,
            ]
        )
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        s = np.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        quaternion = np.array(
            [
                (matrix[2, 1] - matrix[1, 2]) / s,
                0.25 * s,
                (matrix[0, 1] + matrix[1, 0]) / s,
                (matrix[0, 2] + matrix[2, 0]) / s,
            ]
        )
    elif matrix[1, 1] > matrix[2, 2]:
        s = np.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        quaternion = np.array(
            [
                (matrix[0, 2] - matrix[2, 0]) / s,
                (matrix[0, 1] + matrix[1, 0]) / s,
                0.25 * s,
                (matrix[1, 2] + matrix[2, 1]) / s,
            ]
        )
    else:
        s = np.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        quaternion = np.array(
            [
                (matrix[1, 0] - matrix[0, 1]) / s,
                (matrix[0, 2] + matrix[2, 0]) / s,
                (matrix[1, 2] + matrix[2, 1]) / s,
                0.25 * s,
            ]
        )

    if quaternion[0] < 0.0:
        quaternion = -quaternion
    norm = float(np.linalg.norm(quaternion))
    if norm <= 0.0:  # pragma: no cover - a rotation matrix always yields a unit quaternion
        raise ValueError("degenerate rotation matrix")
    return quaternion / norm


def reference_attitude_quaternion(
    force_world_N: np.ndarray, yaw_ref_rad: float, *, epsilon_N: float
) -> np.ndarray:
    """``q_ref_wb`` that points ``+z_b`` along the required force (``P4-AT-1``…``P4-AT-5``)."""
    direction = thrust_direction_from_force(force_world_N, epsilon_N=epsilon_N)
    return quaternion_from_matrix(build_reference_rotation(direction, yaw_ref_rad))
