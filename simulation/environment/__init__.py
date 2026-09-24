"""Environment interface package (L4).

V1 provides gravity through the frozen state equation and the empty disturbance channel
here. See :mod:`simulation.environment.model` for why the channel exists before it has a
model behind it, and why no aerodynamic term is included yet.
"""

from __future__ import annotations

from simulation.environment.model import (
    EnvironmentForces,
    EnvironmentModelProtocol,
    NoDisturbance,
    PureAccelerationEnvironment,
    disturbance_is_zero,
)

__all__ = [
    "EnvironmentForces",
    "EnvironmentModelProtocol",
    "NoDisturbance",
    "PureAccelerationEnvironment",
    "disturbance_is_zero",
]
