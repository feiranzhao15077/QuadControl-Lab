"""Dynamics interface: force/torque aggregation, then the frozen state equation.

WHAT THIS MODULE OWNS, AND WHAT IT DOES NOT
-------------------------------------------
``core/dynamics`` owns the **equations** of motion - Newton-Euler, with the gyroscopic
coupling - and they are frozen. This module owns only the **aggregation**: collecting the
rotor wrench and the environment forces into the single pair that the frozen equation
consumes, and recording what was supplied.

    core/dynamics      owns  xdot = f(x, T, tau, F_dist, tau_dist)
    simulation/dynamics owns  (rotor wrench, environment) -> (T, tau, F_dist, tau_dist)

That split matters because ``core/dynamics.state_derivative`` already accepts distributed
force and torque (``force_dist_world_N`` / ``torque_dist_body_Nm``), so no second equation
is needed and none may be written. Reimplementing it here would create two copies of the
same physics, which is the failure mode Phase 4 already legislated against when it
required the outer loop's shared block to have exactly one implementation.

IMPLEMENTED V1 BOUNDARY
-----------------------
:class:`RigidBodyDynamics` composes rotor moments from injected rotor positions and the
per-rotor output of :func:`core.motor.rotor_forces`, keeps environment disturbances in
their frozen frames, and delegates the actual state equation to ``core.dynamics``.
Rotor positions are injected so this module neither derives geometry nor depends on the
mixer. The composition root must obtain them from the existing geometry authority.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol, runtime_checkable

import numpy as np

from core.dynamics import StateDerivative, state_derivative
from simulation.environment import EnvironmentForces

if TYPE_CHECKING:  # pragma: no cover - typing only
    from core.motor import RotorForces
    from core.params import QuadParams
    from core.state import QuadState

__all__ = ["AggregatedWrench", "DynamicsProtocol", "RigidBodyDynamics"]

_VECTOR_SIZE = 3


@dataclass(frozen=True, slots=True)
class AggregatedWrench:
    """Everything that pushes on the vehicle during one step, in the frozen frames.

    ``total_thrust_N`` acts along ``+z_b`` and ``torque_body_Nm`` is Body FLU; the
    distributed terms are World ENU force and Body FLU torque, matching
    ``core.dynamics.state_derivative``'s own parameter names so that the hand-off needs no
    translation layer (and therefore no place for a frame error to hide).

    ``from_rotors`` records whether the rotor contribution was actually supplied, so a log
    can distinguish "the motors produced nothing" from "the motors were never asked" -
    a distinction that a bare zero vector would destroy.
    """

    total_thrust_N: float
    torque_body_Nm: np.ndarray
    force_dist_world_N: np.ndarray
    torque_dist_body_Nm: np.ndarray
    from_rotors: bool

    def __post_init__(self) -> None:
        thrust = float(self.total_thrust_N)
        if not np.isfinite(thrust) or thrust < 0.0:
            raise ValueError(
                f"total_thrust_N must be finite and >= 0, got {self.total_thrust_N!r}"
            )
        object.__setattr__(self, "total_thrust_N", thrust)
        for name in ("torque_body_Nm", "force_dist_world_N", "torque_dist_body_Nm"):
            array = np.asarray(getattr(self, name), dtype=float)
            if array.shape != (_VECTOR_SIZE,):
                raise ValueError(f"{name} must have {_VECTOR_SIZE} components, got {array.shape}")
            if not np.isfinite(array).all():
                raise ValueError(f"{name} contains a non-finite component")
            frozen = np.array(array, dtype=float, copy=True)
            frozen.setflags(write=False)
            object.__setattr__(self, name, frozen)
        if not isinstance(self.from_rotors, bool):
            raise ValueError("from_rotors must be a bool")


@runtime_checkable
class DynamicsProtocol(Protocol):
    """What the scheduler requires of the dynamics layer.

    A single call returning the state derivative, so the scheduler never has to know how
    the forces were gathered. The returned type is ``core.dynamics.StateDerivative``: this
    layer aggregates, it does not define a new equation object.
    """

    def state_derivative(
        self, *, state: QuadState, params: QuadParams, wrench: AggregatedWrench
    ) -> StateDerivative:
        """Evaluate the frozen state equation for ``state`` under ``wrench``."""


class RigidBodyDynamics:
    """Aggregate physical inputs and call the frozen rigid-body state equation.

    This class contains no acceleration, attitude or angular-rate equation. Its only
    arithmetic is force/moment aggregation. In particular, ``state_derivative`` delegates
    directly to :func:`core.dynamics.state_derivative` so the project retains one dynamics
    authority.
    """

    def aggregate_wrench(
        self,
        *,
        rotor_forces: RotorForces,
        rotor_positions_body_m: np.ndarray,
        environment: EnvironmentForces,
    ) -> AggregatedWrench:
        """Compose rotor and environment contributions in their frozen frames.

        Each rotor thrust acts along ``+z_b``. Its moment is ``r_i x [0, 0, T_i]``;
        the signed yaw reaction is already supplied by ``core.motor`` and is added only
        on ``z_b``. Geometry is injected from its existing owner rather than re-derived.
        """
        thrust = np.asarray(rotor_forces.thrust_N, dtype=float)
        yaw_torque = np.asarray(rotor_forces.yaw_torque_body_Nm, dtype=float)
        if thrust.ndim != 1 or thrust.size == 0:
            raise ValueError(
                "rotor_forces.thrust_N must be a non-empty one-dimensional array"
            )
        if yaw_torque.shape != thrust.shape:
            raise ValueError(
                "rotor force count mismatch: thrust_N and yaw_torque_body_Nm "
                f"have shapes {thrust.shape} and {yaw_torque.shape}"
            )
        if not np.isfinite(thrust).all() or not np.isfinite(yaw_torque).all():
            raise ValueError("rotor force inputs must contain only finite values")
        if (thrust < 0.0).any():
            raise ValueError("rotor thrust must be non-negative")

        positions = np.asarray(rotor_positions_body_m, dtype=float)
        expected_shape = (thrust.size, _VECTOR_SIZE)
        if positions.shape != expected_shape:
            raise ValueError(
                "rotor_positions_body_m must have one Body FLU vector per rotor, "
                f"expected {expected_shape}, got {positions.shape}"
            )
        if not np.isfinite(positions).all():
            raise ValueError("rotor_positions_body_m contains a non-finite component")

        x, y, z = positions.T
        zero = np.zeros_like(thrust)
        moments = np.empty(positions.shape, dtype=float)
        # Each thrust vector has only a z component. Keep the original
        # operations with zero and the row-wise reduction for signed zeros.
        moments[:, 0] = y * thrust - z * zero
        moments[:, 1] = z * zero - x * thrust
        moments[:, 2] = x * zero - y * zero
        torque_body = moments.sum(axis=0)
        torque_body[2] += float(rotor_forces.total_yaw_torque_body_Nm)

        total_thrust = float(rotor_forces.total_thrust_N)
        if not np.isfinite(total_thrust) or total_thrust < 0.0:
            raise ValueError("rotor_forces.total_thrust_N must be finite and non-negative")
        if not np.isfinite(rotor_forces.total_yaw_torque_body_Nm):
            raise ValueError("rotor_forces.total_yaw_torque_body_Nm must be finite")

        return AggregatedWrench(
            total_thrust_N=total_thrust,
            torque_body_Nm=torque_body,
            force_dist_world_N=environment.force_world_N,
            torque_dist_body_Nm=environment.torque_body_Nm,
            from_rotors=True,
        )

    def state_derivative(
        self, *, state: QuadState, params: QuadParams, wrench: AggregatedWrench
    ) -> StateDerivative:
        """Delegate to the sole rigid-body equation implementation in ``core``."""
        return state_derivative(
            state=state,
            params=params,
            total_thrust_N=wrench.total_thrust_N,
            torque_body_Nm=wrench.torque_body_Nm,
            force_dist_world_N=wrench.force_dist_world_N,
            torque_dist_body_Nm=wrench.torque_dist_body_Nm,
        )
