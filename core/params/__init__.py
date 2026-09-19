"""Parameter loading for QuadControl Lab v2.0.

PHASE 2 STATUS: IMPLEMENTED
---------------------------
Phase 1 froze the interface; Phase 2 implements it.

* :class:`~core.params.loader.ParamLoader` - the sanctioned loader (contract C1-C10)
* :func:`load_params` - load ``configs/quad_params.yaml``
* :func:`load_simulation_params` - load ``configs/simulation_params.yaml``
* validation rules V1-V14 (see ``docs/parameter_management.md`` §5)

This package still contains **no physics**: no derived quantities, no dynamics, no
control (contract C10). Rotor positions, the mixing matrix and hover speeds are
computed in :mod:`core.mixer` and :mod:`core.motor`.

Two implementation clarifications are documented in
:mod:`core.params.loader` (CL-1: scope of V1; CL-2: V11 made concrete).
"""

from __future__ import annotations

from core.params.loader import ParamLoader
from core.params.schema import (
    AltitudeControlParams,
    AttitudeControlParams,
    BodyParams,
    ControlLimits,
    ControlParams,
    EnvironmentParams,
    EstimationParams,
    FrameLayout,
    FrameParams,
    Inertia,
    InertiaProducts,
    IntegratorMethod,
    Meta,
    MixerParams,
    MotorParams,
    ParamConsistencyError,
    ParamError,
    ParamLoaderProtocol,
    ParamMissingError,
    ParamProvenance,
    ParamRangeError,
    ParamStatus,
    ParamUnconfirmedError,
    ParamValidationError,
    ParamValueError,
    PositionControlParams,
    QuadParams,
    RateControlParams,
    RotorSpec,
    SimulationParams,
    SpinDirection,
    Vector3,
    load_params,
    load_simulation_params,
)

__all__ = [
    "AltitudeControlParams",
    "AttitudeControlParams",
    "BodyParams",
    "ControlLimits",
    "ControlParams",
    "EnvironmentParams",
    "EstimationParams",
    "FrameLayout",
    "FrameParams",
    "Inertia",
    "InertiaProducts",
    "IntegratorMethod",
    "Meta",
    "MixerParams",
    "MotorParams",
    "ParamConsistencyError",
    "ParamError",
    "ParamLoader",
    "ParamLoaderProtocol",
    "ParamMissingError",
    "ParamProvenance",
    "ParamRangeError",
    "ParamStatus",
    "ParamUnconfirmedError",
    "ParamValidationError",
    "ParamValueError",
    "PositionControlParams",
    "QuadParams",
    "RateControlParams",
    "RotorSpec",
    "SimulationParams",
    "SpinDirection",
    "Vector3",
    "load_params",
    "load_simulation_params",
]
