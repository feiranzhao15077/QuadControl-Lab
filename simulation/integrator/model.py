"""The formal integrator: a pure state-advance function (Phase 6-1).

WHY THIS IS A SEPARATE MODULE, AND NOT THE VERIFICATION RK4
-----------------------------------------------------------
Ruling ``P3B3C-O-1`` is closed with "RK4 remains verification-only", and **D-054①** adds
that Phase 6 must implement the real integrator **independently**: lifting the harness
loop would carry a verification shortcut into the product. So this module exists on its
own, and:

* it does **not** import ``experiments/`` (nor may it ever);
* it makes **no quadrotor assumption** - it advances whatever the caller supplies as
  ``dx/dt = f(x)``, and knows nothing about quaternions, thrust or torque;
* its behaviour is pinned by ``SimulationParams`` (method, step policy, renormalisation),
  which the caller injects.

The verification RK4 and this integrator may agree numerically on a scenario. That would
be reassuring but is **not** the point: the point is that they can disagree, because they
are different code. A shared implementation could not disagree with itself.

WHAT PHASE 6 MUST FILL IN
-------------------------
The actual step policies. :class:`ExplicitEulerIntegrator` here is the simplest correct
policy, kept because a zero-order method is the only one whose single-step behaviour is
obvious enough to test directly. RK4 - and the order-of-accuracy study the baseline notes
call for (``simulation_params.yaml``: "revisit after the M-20/M-22 convergence study") -
belong to the implementation phase, together with the quaternion renormalisation policy
that belongs to the *state*, not to the integrator's arithmetic.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol, runtime_checkable

import numpy as np

__all__ = [
    "STATE_DIMENSION",
    "DerivativeFn",
    "ExplicitEulerIntegrator",
    "IntegratorProtocol",
    "IntegratorStepResult",
]

#: Length of the state vector ``[p_w, v_w, q_wb, omega_b]`` (13, C-5).
STATE_DIMENSION = 13

#: The state derivative as a plain vector. A callable rather than ``(x, t)`` because
#: fixed-step integration of an autonomous system needs no explicit time argument; a
#: time-varying force enters through the closure, which keeps this signature honest about
#: what the integrator actually consumes.
DerivativeFn = Callable[[np.ndarray], np.ndarray]


@dataclass(frozen=True, slots=True)
class IntegratorStepResult:
    """One advance: the new state plus the observables a log must be able to record.

    ``quaternion_norm_error_before`` is the drift measured **before** any renormalisation,
    because that is the quantity ``M-06`` exists to make observable; reporting only the
    post-normalisation error would hide exactly the numerical degradation the monitor is
    for.
    """

    state: np.ndarray
    quaternion_norm_error_before: float
    quaternion_norm_error_after: float

    def __post_init__(self) -> None:
        frozen = np.array(np.asarray(self.state, dtype=float), dtype=float, copy=True)
        frozen.setflags(write=False)
        object.__setattr__(self, "state", frozen)


@runtime_checkable
class IntegratorProtocol(Protocol):
    """What the scheduler requires of an integrator.

    Kept minimal on purpose: the scheduler only ever needs "advance this state by this
    period". Anything else (adaptivity, event detection) is not in V1 and adding it here
    would let the scheduler depend on machinery it does not use.
    """

    def step(
        self, *, derivative: DerivativeFn, state: np.ndarray, dt_s: float
    ) -> IntegratorStepResult:
        """Advance ``state`` by ``dt_s``."""


class ExplicitEulerIntegrator:
    """First-order forward Euler: ``x_{k+1} = x_k + dt * f(x_k)``.

    Deliberately minimal and deliberately not the intended production method. Its value in
    Phase 6-1 is that it is the one policy whose behaviour is verifiable by hand, so the
    *plumbing* (clock, scheduler, state shape, drift reporting) can be tested before the
    numerics are chosen. The numerical method is a decision for the implementation phase,
    guided by ``SimulationParams.integrator_method``.
    """

    def __init__(self, *, renormalise_quaternion: bool = True) -> None:
        self._renormalise = bool(renormalise_quaternion)

    @property
    def renormalise_quaternion(self) -> bool:
        return self._renormalise

    def step(
        self, *, derivative: DerivativeFn, state: np.ndarray, dt_s: float
    ) -> IntegratorStepResult:
        vector = np.asarray(state, dtype=float)
        if vector.shape != (STATE_DIMENSION,):
            raise ValueError(
                f"state must have {STATE_DIMENSION} components (C-5), got shape {vector.shape}"
            )
        if not np.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive and finite, got {dt_s!r}")

        slope = np.asarray(derivative(vector), dtype=float)
        if slope.shape != (STATE_DIMENSION,):
            raise ValueError(
                f"the derivative must have {STATE_DIMENSION} components, got shape {slope.shape}"
            )

        advanced = vector + dt_s * slope

        before = float(abs(np.linalg.norm(advanced[6:10]) - 1.0))
        if self._renormalise:
            norm = float(np.linalg.norm(advanced[6:10]))
            if norm > 0.0:
                advanced[6:10] = advanced[6:10] / norm
        after = float(abs(np.linalg.norm(advanced[6:10]) - 1.0))

        return IntegratorStepResult(
            state=advanced,
            quaternion_norm_error_before=before,
            quaternion_norm_error_after=after,
        )
