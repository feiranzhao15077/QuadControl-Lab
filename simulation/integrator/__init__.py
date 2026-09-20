"""The formal integrator package (L4).

:mod:`simulation.integrator.model` holds the state-advance implementation. The integrator
is a **pure step function**: it knows nothing about quadrotors, controllers or files, and
takes the derivative as a callable. That keeps it independently testable and makes the
"no quadrotor assumption" boundary in ``docs/simulation/phase6_simulation_architecture.md``
§3.1 structural rather than aspirational.
"""

from __future__ import annotations

from simulation.integrator.model import (
    STATE_DIMENSION,
    DerivativeFn,
    ExplicitEulerIntegrator,
    IntegratorProtocol,
    IntegratorStepResult,
    RungeKutta4Integrator,
)

__all__ = [
    "STATE_DIMENSION",
    "DerivativeFn",
    "ExplicitEulerIntegrator",
    "IntegratorProtocol",
    "IntegratorStepResult",
    "RungeKutta4Integrator",
]
