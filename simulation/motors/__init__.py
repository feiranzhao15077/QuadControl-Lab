"""Motor/rotor interface package (L4).

Data structures and the protocol for rotor dynamics. ``core/motor`` keeps the frozen
quasi-static mapping; this package adds the speed state that a real rotor has. See
:mod:`simulation.motors.model` for the lag model, why it defaults to off, and the frozen
division of labour over the square root.
"""

from __future__ import annotations

from simulation.motors.model import (
    FirstOrderRotorModel,
    MotorCommandError,
    RotorCommand,
    RotorDynamicsSpec,
    RotorModelProtocol,
    RotorState,
    RotorStateError,
    RotorStepResult,
    RotorTimingError,
)

__all__ = [
    "FirstOrderRotorModel",
    "MotorCommandError",
    "RotorCommand",
    "RotorDynamicsSpec",
    "RotorModelProtocol",
    "RotorState",
    "RotorStateError",
    "RotorStepResult",
    "RotorTimingError",
]
