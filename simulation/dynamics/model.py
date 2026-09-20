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

WHAT PHASE 6 MUST FILL IN
-------------------------
The concrete aggregator: composing the rotor torque from per-rotor thrust and moment arms,
and applying that plus the environment contribution to ``state_derivative``. Neither is
implemented in Phase 6-1.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol, runtime_checkable

import numpy as np

if TYPE_CHECKING:  # pragma: no cover - typing only
    from core.dynamics import StateDerivative
    from core.params import QuadParams
    from core.state import QuadState

__all__ = ["AggregatedWrench", "DynamicsProtocol"]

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
        for name in ("torque_body_Nm", "force_dist_world_N", "torque_dist_body_Nm"):
            array = np.asarray(getattr(self, name), dtype=float).reshape(-1)
            if array.shape != (_VECTOR_SIZE,):
                raise ValueError(f"{name} must have {_VECTOR_SIZE} components, got {array.shape}")
            frozen = np.array(array, dtype=float, copy=True)
            frozen.setflags(write=False)
            object.__setattr__(self, name, frozen)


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
