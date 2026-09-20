"""Motor/rotor interface: command -> rotor speed -> thrust and torque (Phase 6-1).

THE CHAIN
---------
    core/mixer        Wrench -> n_cmd = omega^2        (frozen contract, CF-11 / D-022)
    simulation/motors n_cmd -> omega                   (rotor dynamics; THIS module)
    core/motor        omega -> RotorForces             (quasi-static mapping, frozen)
    simulation/dynamics composes the delivered forces into a wrench

``core/motor`` owns the **mapping**; this module owns the **rotor dynamics**. Neither may
do the other's job: restating the mapping would create a second copy of frozen physics,
and putting the lag inside ``core/motor`` would put time into a module that has none.

THE FIRST-ORDER MODEL, AND WHY IT IS DISABLED BY DEFAULT
--------------------------------------------------------
The intended rotor model is ``tau_m * domega/dt = omega_cmd - omega``. It is **supported by
this interface but must default to off**, because:

* **CF-9** froze the quasi-static motor with ``first_order_time_constant_s = 0.0`` as a
  *hard* constraint (rule V13). Enabling a lag by default would contradict a frozen
  ruling on the day the module is created.
* No parameter currently carries a lag constant, and adding one would change
  ``configs/simulation_params.yaml`` and therefore require a ``baseline_id`` bump (SEP-3).

So the lag is a **capability**, switched on by supplying a non-zero :attr:`tau_m_s`. The
robustness scenario "motor delay" (design document §9.2) is what will switch it on.

THE SQUARE ROOT, AND WHERE IT BELONGS
-------------------------------------
The mixer emits ``n = omega^2`` and CF-11 defers the square root to ``core/motor``. But a
lag acts on ``omega``, not on ``omega^2``, so a rotor-dynamics layer must recover
``omega_cmd`` itself. The division of labour frozen here is:

* ``simulation/motors`` converts the **command** (``n_cmd -> omega_cmd``) and integrates;
* ``core/motor`` performs the **physical mapping** (``omega -> thrust``), unchanged.

The two never overlap: one concerns what was asked for, the other what the hardware gives.
Registered as ``P6-0-O-3`` for confirmation.

WHAT PHASE 6 MUST FILL IN
-------------------------
:meth:`RotorModel.step` - the integration of the lag, the ``dt / tau_m < 1`` stability
check, and the delegation to ``core.motor.rotor_forces``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol, runtime_checkable

import numpy as np

if TYPE_CHECKING:  # pragma: no cover - typing only
    from core.motor import RotorForces
    from core.params import QuadParams

__all__ = ["RotorCommand", "RotorModelProtocol", "RotorState", "RotorStepResult"]

_ROTOR_COUNT_V1 = 4


class MotorCommandError(ValueError):
    """A rotor command that cannot be interpreted (a contract violation)."""


@dataclass(frozen=True, slots=True)
class RotorCommand:
    """The mixer's output for one step: squared rotor speeds ``n = omega^2`` (CF-11).

    Carrying ``omega^2`` rather than ``omega`` keeps the frozen mixer contract intact and
    makes the im/possible distinction explicit: a negative component is not a speed, it is
    a request for a rotor to run backwards, which SA-3 already refuses upstream. If one
    arrives anyway it is an error, not something to clip - clipping would hide the very
    failure the allocator is supposed to report.
    """

    rotor_speed_squared_radps2: np.ndarray

    def __post_init__(self) -> None:
        array = np.asarray(self.rotor_speed_squared_radps2, dtype=float).reshape(-1)
        if array.shape != (_ROTOR_COUNT_V1,):
            raise MotorCommandError(
                f"expected {_ROTOR_COUNT_V1} rotor commands (V1 X frame), got shape {array.shape}"
            )
        if not np.all(np.isfinite(array)):
            raise MotorCommandError("rotor commands contain a non-finite component")
        if np.any(array < 0.0):
            raise MotorCommandError(
                "rotor commands are squared speeds and cannot be negative; a negative value "
                "means the allocation should have failed (SA-3), not that it should be clipped"
            )
        frozen = np.array(array, dtype=float, copy=True)
        frozen.setflags(write=False)
        object.__setattr__(self, "rotor_speed_squared_radps2", frozen)

    @property
    def rotor_speed_radps(self) -> np.ndarray:
        """``omega_cmd`` recovered from ``n``; a command conversion, not the physical mapping."""
        return np.sqrt(self.rotor_speed_squared_radps2)


@dataclass(frozen=True, slots=True)
class RotorState:
    """The rotor speeds the vehicle actually has, in rad/s.

    This is the state the motor layer exists to carry: the mixer describes what is wanted,
    ``core/motor`` maps a speed to a force, and only this object knows the speed that is
    actually present once the lag has been integrated.
    """

    rotor_speed_radps: np.ndarray

    def __post_init__(self) -> None:
        array = np.asarray(self.rotor_speed_radps, dtype=float).reshape(-1)
        if array.shape != (_ROTOR_COUNT_V1,):
            raise MotorCommandError(
                f"expected {_ROTOR_COUNT_V1} rotor speeds, got shape {array.shape}"
            )
        if not np.all(np.isfinite(array)):
            raise MotorCommandError("rotor speeds contain a non-finite component")
        frozen = np.array(array, dtype=float, copy=True)
        frozen.setflags(write=False)
        object.__setattr__(self, "rotor_speed_radps", frozen)

    @property
    def rotor_speed_squared_radps2(self) -> np.ndarray:
        """``omega^2``, the form ``core.motor`` and the mixer both speak."""
        return self.rotor_speed_radps**2

    @classmethod
    def at_rest(cls) -> RotorState:
        """The only state a scenario may start from without stating an initial condition.

        Zero is honest: ``omega_min`` is 0 in the baseline, so "at rest" is reachable and
        does not smuggle in a hover guess.
        """
        return cls(rotor_speed_radps=np.zeros(_ROTOR_COUNT_V1, dtype=float))


@dataclass(frozen=True, slots=True)
class RotorStepResult:
    """One rotor-dynamics step: the new speed, the delivered forces, and the saturation facts."""

    state: RotorState
    forces: RotorForces
    #: True when the quasi-static path was taken (``tau_m_s == 0``), so a log can show
    #: whether rotor dynamics were active at all.
    quasi_static: bool


@runtime_checkable
class RotorModelProtocol(Protocol):
    """What the scheduler requires of the motor layer."""

    @property
    def tau_m_s(self) -> float:
        """The first-order lag constant; ``0.0`` selects the quasi-static path (CF-9)."""

    def step(
        self, *, command: RotorCommand, state: RotorState, params: QuadParams, dt_s: float
    ) -> RotorStepResult:
        """Advance the rotor speeds by ``dt_s`` and report the forces they produce."""
