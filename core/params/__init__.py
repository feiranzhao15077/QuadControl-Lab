"""Parameter loading interface for QuadControl Lab v2.0.

PHASE 1 SCOPE (frozen interface, deliberately inert implementation)
------------------------------------------------------------------
This package freezes the *interface* by which the platform obtains physical and
simulation parameters. Per the Phase 1 instruction ("design only, do not
implement complex functionality") this package:

* **DOES** declare the frozen value objects, the error taxonomy, the loader
  protocol and the public function signatures;
* **DOES NOT** read or parse YAML;
* **DOES NOT** implement any validation rule (V1-V11);
* **DOES NOT** contain any physics, dynamics, control or simulation code.

Every public callable raises :class:`NotImplementedError` until Phase 2.

Contract summary (normative text in ``docs/parameter_management.md`` §7 and
``core/params/README.md``):

1. single entry point into ``configs/quad_params.yaml``;
2. read-only result objects (frozen dataclasses);
3. no module-level mutable global cache;
4. explicit unit suffixes on every field name;
5. validation happens at load time and reports *all* violations at once;
6. provenance (source path, content hash, schema version) travels with the result;
7. ``null`` is a hard error - never a fallback to a default;
8. test injection is possible from an in-memory mapping through the same path.
"""

from __future__ import annotations

from core.params.schema import (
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
    ParamLoader,
    ParamMissingError,
    ParamProvenance,
    ParamRangeError,
    ParamStatus,
    ParamUnconfirmedError,
    ParamValueError,
    QuadParams,
    RotorSpec,
    SimulationParams,
    SpinDirection,
    Vector3,
    load_params,
    load_simulation_params,
)

__all__ = [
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
    "ParamMissingError",
    "ParamProvenance",
    "ParamRangeError",
    "ParamStatus",
    "ParamUnconfirmedError",
    "ParamValueError",
    "QuadParams",
    "RotorSpec",
    "SimulationParams",
    "SpinDirection",
    "Vector3",
    "load_params",
    "load_simulation_params",
]
