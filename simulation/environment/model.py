"""Environment interface: forces and torques that are not produced by the rotors (Phase 6-1).

V1 SCOPE
--------
Gravity only - and gravity is not even applied here, because ``core/dynamics`` already
includes it in the state equation. What this module owns in V1 is therefore the **empty
disturbance channel**: ``F_dist`` and ``tau_dist``, which ``state_derivative`` already
accepts as optional arguments.

That is not a placeholder for its own sake. It is the extension point the design document
(§6.3) reserves, and it exists now so that wind, ground effect and aerodynamic drag can be
added later as a new implementation behind an unchanged interface - rather than as a
change to the scheduler, the dynamics layer or the frozen equation.

WHY NO AERODYNAMIC MODEL IS INCLUDED
------------------------------------
No aerodynamic coefficient exists anywhere in the parameter set, and adding one would mean
new physical parameters, an ADR and a ``baseline_id`` bump. Introducing the model without
the parameters would require inventing numbers, which is exactly what the project's
parameter discipline forbids.

WHAT PHASE 6 MUST FILL IN
-------------------------
A wind/gust model, ground effect, and aerodynamic drag - each behind this same interface,
each with its own parameters and ruling. Determinism matters when that happens: a gust
model must draw from a seeded local generator, like the sensor noise, so results stay
reproducible.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol, runtime_checkable

import numpy as np

if TYPE_CHECKING:  # pragma: no cover - typing only
    from core.state import QuadState

__all__ = [
    "EnvironmentModelProtocol",
    "NoDisturbance",
    "PureAccelerationEnvironment",
    "disturbance_is_zero",
]

_VECTOR_SIZE = 3


@dataclass(frozen=True, slots=True)
class EnvironmentForces:
    """Distributed force and torque from the environment, in the frozen frames.

    ``force_world_N`` is World ENU and ``torque_body_Nm`` is Body FLU, matching the names
    and frames ``core.dynamics.state_derivative`` already expects, so passing them through
    needs no conversion - and therefore creates no opportunity for a frame error.
    """

    force_world_N: np.ndarray
    torque_body_Nm: np.ndarray

    def __post_init__(self) -> None:
        for name in ("force_world_N", "torque_body_Nm"):
            array = np.asarray(getattr(self, name), dtype=float).reshape(-1)
            if array.shape != (_VECTOR_SIZE,):
                raise ValueError(f"{name} must have {_VECTOR_SIZE} components, got {array.shape}")
            if not np.all(np.isfinite(array)):
                raise ValueError(f"{name} contains a non-finite component")
            frozen = np.array(array, dtype=float, copy=True)
            frozen.setflags(write=False)
            object.__setattr__(self, name, frozen)

    @property
    def is_zero(self) -> bool:
        return not np.any(self.force_world_N) and not np.any(self.torque_body_Nm)


@runtime_checkable
class EnvironmentModelProtocol(Protocol):
    """What the scheduler requires of the environment layer."""

    def forces(self, *, state: QuadState, time_s: float) -> EnvironmentForces:
        """Distributed force and torque acting on the vehicle at ``time_s``."""


@runtime_checkable
class PureAccelerationEnvironment(EnvironmentModelProtocol, Protocol):
    """Environment whose force evaluation changes no discrete or external state.

    Implementations declare that ``forces`` does not mutate internal state, clock,
    RNG, or logger, and does not trigger simulation events. Phase 1 additionally
    admits only the exact ``NoDisturbance`` implementation.
    """

    @property
    def pure_acceleration_evaluation(self) -> bool:
        """Whether this implementation declares the pure evaluation contract."""


class NoDisturbance:
    """The V1 environment: no distributed force and no torque.

    Named for what it does rather than called ``Environment`` so that a log records
    explicitly that disturbances were absent, rather than leaving a reader to infer it from
    an all-zero vector. ``core/dynamics`` applies gravity itself, so "no disturbance" is
    the complete and correct V1 statement.
    """

    @property
    def pure_acceleration_evaluation(self) -> bool:
        """``forces`` has no state, RNG, clock, logger, or event side effects."""
        return True

    def forces(self, *, state: QuadState, time_s: float) -> EnvironmentForces:
        del state, time_s  # V1 has no state- or time-dependence to evaluate
        return EnvironmentForces(
            force_world_N=np.zeros(_VECTOR_SIZE, dtype=float),
            torque_body_Nm=np.zeros(_VECTOR_SIZE, dtype=float),
        )


def disturbance_is_zero(forces: EnvironmentForces) -> bool:
    """Whether a disturbance record is exactly zero.

    Provided so that a test or a log check can assert the V1 claim without duplicating the
    comparison - and so the assertion is written once, against the same definition.
    """
    return forces.is_zero
