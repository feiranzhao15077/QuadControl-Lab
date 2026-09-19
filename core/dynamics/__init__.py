"""Quadrotor rigid-body dynamics.

Frozen model (Phase 1) / implementation (Phase 2):

* :func:`inertia_tensor_body_kgm2` - formula D-1
* :func:`state_derivative` - the frozen state equation D-17, built from D-5, D-6,
  D-11/D-12 and the attitude kinematics C-19
* :func:`hover_collective_thrust_N` - formula D-20

Scope boundary: this package computes ``xdot`` from a state and physical inputs.
It does **not** integrate (no integrator in Phase 2), does **not** decide how thrust
and torque are produced (that is :mod:`core.mixer` and :mod:`core.motor`), and
contains **no control law** - no PID, no attitude loop, no position loop.

The model assumes a rigid body with its centre of mass at the body-frame origin
(assumption A-02, enforced by parameter check V12), so the CoM-form Euler equation
D-11 applies directly.
"""

from __future__ import annotations

from core.dynamics.rigid_body import (
    DERIVATIVE_DIMENSION,
    StateDerivative,
    angular_velocity_cross_matrix,
    body_rate_derivative_body_radps2,
    hover_collective_thrust_N,
    inertia_tensor_body_kgm2,
    state_derivative,
)

__all__ = [
    "DERIVATIVE_DIMENSION",
    "StateDerivative",
    "angular_velocity_cross_matrix",
    "body_rate_derivative_body_radps2",
    "hover_collective_thrust_N",
    "inertia_tensor_body_kgm2",
    "state_derivative",
]
