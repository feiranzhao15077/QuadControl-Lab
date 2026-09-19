"""State representation and attitude algebra.

Frozen scope (Phase 1) / implementation (Phase 2):

* :mod:`core.state.quaternion` - attitude algebra: rotation matrices (C-9),
  Hamilton product (C-14), kinematics (C-19), Euler ZYX (C-23)
* :mod:`core.state.state` - the 13-dimensional state container (S-1), its
  renormalisation policy (S-2/S-3) and its derived quantities (S-4..S-7')

This package performs **no integration, no dynamics and no estimation**: it is the
shared vocabulary that ``core.dynamics``, ``core.motor`` and ``core.mixer`` use.
The estimator protocol (goal 6) is Phase 5 work and is not implemented here.
"""

from __future__ import annotations

from core.state.errors import QuaternionError, StateError
from core.state.quaternion import (
    QUATERNION_SIZE,
    UNIT_NORM_TOLERANCE,
    VECTOR_SIZE,
    euler_zyx_from_quaternion,
    identity_quaternion,
    is_unit_quaternion,
    quaternion_conjugate,
    quaternion_derivative,
    quaternion_from_euler_zyx,
    quaternion_from_rotation,
    quaternion_inverse,
    quaternion_multiply,
    quaternion_norm,
    rotate_body_to_world,
    rotate_world_to_body,
    rotation_from_quaternion,
    skew_symmetric,
)
from core.state.state import STATE_DIMENSION, QuadState, stationary_state

__all__ = [
    "QUATERNION_SIZE",
    "STATE_DIMENSION",
    "UNIT_NORM_TOLERANCE",
    "VECTOR_SIZE",
    "QuadState",
    "QuaternionError",
    "StateError",
    "euler_zyx_from_quaternion",
    "identity_quaternion",
    "is_unit_quaternion",
    "quaternion_conjugate",
    "quaternion_derivative",
    "quaternion_from_euler_zyx",
    "quaternion_from_rotation",
    "quaternion_inverse",
    "quaternion_multiply",
    "quaternion_norm",
    "rotate_body_to_world",
    "rotate_world_to_body",
    "rotation_from_quaternion",
    "skew_symmetric",
    "stationary_state",
]
