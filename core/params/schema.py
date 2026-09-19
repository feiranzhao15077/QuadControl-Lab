"""Frozen parameter value objects and loader interface (Phase 1 skeleton).

DESIGN-ONLY NOTICE
------------------
Phase 1 freezes the *shape* of the parameter interface. No YAML parsing and no
validation logic lives here; :func:`load_params` and
:func:`load_simulation_params` raise :class:`NotImplementedError`.

The field names below mirror the YAML keys **including their unit suffixes**, as
required by ``docs/parameter_management.md`` §7.4. Do not rename them to shorter
Python-style names: the suffix is the unit contract.

Rule mapping (declared, not implemented here)
---------------------------------------------
===========================  ==================================================
:class:`ParamMissingError`   V1  ``null`` / missing key is a hard error
:class:`ParamUnconfirmedError` V2 ``meta.status != confirmed`` blocks simulation
:class:`ParamValueError`     V3  non-finite or wrongly typed value
:class:`ParamRangeError`     V4, V8, V9, V10  bounds and sign constraints
:class:`ParamConsistencyError` V5, V6, V7, V11 cross-field consistency
===========================  ==================================================
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from enum import IntEnum, StrEnum
from pathlib import Path
from typing import Any, Protocol, runtime_checkable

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
    "ParamLoaderProtocol",
    "ParamMissingError",
    "ParamProvenance",
    "ParamRangeError",
    "ParamStatus",
    "ParamUnconfirmedError",
    "ParamValidationError",
    "ParamValueError",
    "QuadParams",
    "RotorSpec",
    "SimulationParams",
    "SpinDirection",
    "Vector3",
    "load_params",
    "load_simulation_params",
]


# =============================================================================
# Error taxonomy
# =============================================================================
class ParamError(Exception):
    """Base class for every parameter problem.

    Loaders must raise a subclass rather than a bare ``Exception``, and must
    report *all* violations in one attempt (see ``parameter_management.md`` §7.5).
    """

    rule_ids: tuple[str, ...] = ()

    def __init__(self, message: str, *, key_path: str | None = None) -> None:
        self.key_path = key_path
        super().__init__(f"[{key_path}] {message}" if key_path else message)


class ParamMissingError(ParamError):
    """V1 - a required key is absent or explicitly ``null``.

    ``null`` must never fall back to a code default; that is the whole point of
    keeping the single source of truth meaningful.
    """

    rule_ids = ("V1",)


class ParamUnconfirmedError(ParamError):
    """V2 - ``meta.status`` is not ``confirmed``, so simulation must not run."""

    rule_ids = ("V2",)


class ParamValueError(ParamError):
    """V3 - value is non-finite (``NaN``/``Inf``) or has the wrong type."""

    rule_ids = ("V3",)


class ParamRangeError(ParamError):
    """V4/V8/V9/V10 - value violates a bound or sign constraint."""

    rule_ids = ("V4", "V8", "V9", "V10")


class ParamConsistencyError(ParamError):
    """V5/V6/V7/V11/V12/V13/V14 - individually valid values that contradict each other."""

    rule_ids = ("V5", "V6", "V7", "V11", "V12", "V13", "V14")


class ParamValidationError(ParamError):
    """Aggregate raised once when a load attempt produced one or more violations.

    Contract C5 requires a single failure that reports *every* violation rather
    than stopping at the first one. ``violations`` holds the individual
    :class:`ParamError` instances, each carrying its own ``key_path`` and
    ``rule_ids``.
    """

    rule_ids = ("C5",)

    def __init__(self, violations: list[ParamError] | tuple[ParamError, ...]) -> None:
        self.violations: tuple[ParamError, ...] = tuple(violations)
        summary = "; ".join(str(v) for v in self.violations)
        super().__init__(f"{len(self.violations)} parameter violation(s): {summary}")

    def key_paths(self) -> tuple[str, ...]:
        """Every reported key path, in reporting order."""
        return tuple(v.key_path for v in self.violations if v.key_path)


# =============================================================================
# Enumerations - frozen by Phase 1
# =============================================================================
class ParamStatus(StrEnum):
    """Lifecycle state of a parameter file (``meta.status``)."""

    UNCONFIRMED = "unconfirmed"
    CONFIRMED = "confirmed"


class FrameLayout(StrEnum):
    """Frozen airframe layout.

    Phase 1 froze the X configuration (``docs/theory/mixer_model.md`` §2.1).
    Adding another member is a breaking schema change and requires an ADR plus a
    ``meta.schema_version`` bump.
    """

    X = "X"


class SpinDirection(IntEnum):
    """Rotor spin about ``+z_b`` by the right-hand rule (``frame.rotors[i].spin``).

    ``CCW`` is ``+1`` (counter-clockwise seen from above), ``CW`` is ``-1``.
    """

    CW = -1
    CCW = 1


class IntegratorMethod(StrEnum):
    """Numerical integration method (``configs/simulation_params.yaml``)."""

    EULER = "euler"
    RK4 = "rk4"


# =============================================================================
# Primitive value objects
# =============================================================================
@dataclass(frozen=True, slots=True)
class Vector3:
    """A three-component physical vector.

    The *frame* is not stored here: it is fixed by the owning field name
    (``_body`` / ``_world``) and by ``docs/theory/coordinate_convention.md``.
    """

    x: float
    y: float
    z: float


@dataclass(frozen=True, slots=True)
class Inertia:
    """Principal moments of inertia about the body axes (``body.inertia_kgm2``)."""

    Ixx: float
    Iyy: float
    Izz: float


@dataclass(frozen=True, slots=True)
class InertiaProducts:
    """Products of inertia, body frame (``body.inertia_products_kgm2``).

    Stored as the products themselves; the minus signs appear in the inertia
    tensor definition (``docs/theory/rigid_body_dynamics.md`` formula D-1).
    """

    Ixy: float
    Ixz: float
    Iyz: float


# =============================================================================
# Parameter groups - one class per ``configs/quad_params.yaml`` top-level group
# =============================================================================
@dataclass(frozen=True, slots=True)
class Meta:
    """``meta`` - provenance and freezing status of the parameter file."""

    schema_version: str
    status: ParamStatus
    confirmed_by: str | None
    confirmed_at: str | None
    units_policy: str
    frames_ref: str
    policy_ref: str
    note: str


@dataclass(frozen=True, slots=True)
class BodyParams:
    """``body`` - rigid body properties. See ``docs/theory/rigid_body_dynamics.md``.

    ``com_offset_body_m`` is frozen to ``[0, 0, 0]`` by the centre-of-mass ruling
    (AS-2 / D-019). Check V12 must reject a non-zero offset: it would invalidate the
    CoM-form Euler equation (formula D-11).
    """

    mass_kg: float
    inertia_kgm2: Inertia
    inertia_products_kgm2: InertiaProducts
    com_offset_body_m: Vector3
    drag_coefficient_linear_body: Vector3
    drag_coefficient_angular_body: Vector3


@dataclass(frozen=True, slots=True)
class RotorSpec:
    """One rotor entry of ``frame.rotors``.

    Rotor *positions* are deliberately absent: with the layout frozen to X they
    are derived from ``frame.arm_length_m`` (``docs/theory/mixer_model.md`` §2.1,
    formula X-3/X-4). Storing them as well would create a second source of truth.
    """

    id: int
    spin: SpinDirection


@dataclass(frozen=True, slots=True)
class FrameParams:
    """``frame`` - geometry and rotor layout (X configuration frozen in Phase 1)."""

    layout: FrameLayout
    arm_length_m: float
    rotor_count: int
    rotor_plane_offset_body_m: float
    rotors: tuple[RotorSpec, ...]


@dataclass(frozen=True, slots=True)
class MotorParams:
    """``motor`` - motor and propeller model. See ``docs/theory/motor_model.md``.

    ``first_order_time_constant_s`` is frozen to ``0.0`` by the quasi-static ruling
    (AS-1 / D-018). Check V13 must reject any non-zero value, because motor dynamics
    would require augmenting the frozen 13-dimensional state to ``13 + N``.
    """

    thrust_coefficient_kT_N_per_radps2: float
    torque_coefficient_kQ_Nm_per_radps2: float
    thrust_curve_order: int
    thrust_curve_coefficients: tuple[float, ...] | None
    first_order_time_constant_s: float
    omega_min_radps: float
    omega_max_radps: float
    command_lower_bound: float
    command_upper_bound: float
    rotor_direction_unbalance: float | None


@dataclass(frozen=True, slots=True)
class MixerParams:
    """``mixer`` - control allocation settings (Phase 1 review: frozen).

    ``mixing_matrix`` is always ``None`` in the file: the matrix is *derived* from
    geometry and motor coefficients (``docs/theory/mixer_model.md`` formula X-7),
    never authored by hand.

    ``saturation_strategy`` is frozen to ``"SA-3"`` (global scaling, formula X-22).
    Per the final feasibility ruling (N-8 / D-024) the allocator must:
    scale globally when only the upper bound is exceeded; attempt positive
    proportional scaling when a component falls below ``omega_min**2``; and when
    that cannot repair the request, return an ``AllocationFailure`` recording
    requested wrench, raw allocation ``n0``, violation indices and a failure reason
    (``docs/theory/mixer_model.md`` §6.4). Clipping and silent modification are
    forbidden, so the allocator's output is NOT a bare ``n`` vector.

    ``allocator_output`` is frozen to ``"n_omega_squared"``: the allocator emits
    ``n = omega**2`` and never ``omega``; the square root is taken in ``core.motor``
    (formula X-23 / decision D-022).
    """

    mixing_matrix: None
    allocation_method: str | None
    saturation_strategy: str | None
    allocator_output: str | None
    torque_sign_convention_ref: str


@dataclass(frozen=True, slots=True)
class EnvironmentParams:
    """``environment`` - gravity, air and disturbance inputs."""

    gravity_mps2: float
    air_density_kgpm3: float | None
    wind_velocity_world_mps: Vector3
    ground_effect_enabled: bool | None


@dataclass(frozen=True, slots=True)
class EstimationParams:
    """``estimation`` - sensor and state-estimation interface (Phase 5)."""

    imu_accel_noise_std_mps2: float | None
    imu_gyro_noise_std_radps: float | None
    imu_bias_random_walk: float | None
    estimator: str | None


@dataclass(frozen=True, slots=True)
class ControlLimits:
    """``control.limits`` - saturation limits applied by the control layer."""

    max_tilt_rad: float | None
    max_thrust_N: float | None


@dataclass(frozen=True, slots=True)
class ControlParams:
    """``control`` - control gains (tuning results, not vehicle properties)."""

    rate: Mapping[str, float] | None
    attitude: Mapping[str, float] | None
    altitude: Mapping[str, float] | None
    position: Mapping[str, float] | None
    limits: ControlLimits


@dataclass(frozen=True, slots=True)
class ParamProvenance:
    """Traceability record attached to every loaded parameter set.

    No wall-clock timestamp is recorded on purpose: results must be reproducible
    from (content hash, schema version, commit) alone.
    """

    source_path: Path
    source_sha256: str
    schema_version: str


@dataclass(frozen=True, slots=True)
class QuadParams:
    """The complete, read-only physical parameter set.

    Instances are immutable by construction. The loader is the only sanctioned
    producer, and it must be the only component that touches the filesystem.
    """

    meta: Meta
    body: BodyParams
    frame: FrameParams
    motor: MotorParams
    mixer: MixerParams
    environment: EnvironmentParams
    estimation: EstimationParams
    control: ControlParams
    provenance: ParamProvenance


@dataclass(frozen=True, slots=True)
class SimulationParams:
    """Numerical / simulation settings from ``configs/simulation_params.yaml``.

    Deliberately separate from :class:`QuadParams`: these are *method* choices,
    not physical facts, and they must never be mixed into the physical file.
    The separation itself is frozen (decision D-023, criteria SEP-1..SEP-4) and is
    enforced by check V14, which rejects overlapping key spaces in either direction.

    ``baseline_id`` carries the retained baseline designation (ruling N-6 / D-026):
    recorded experiments cite this id alongside the file hash (SEP-3), and any
    value change must publish a new id rather than editing the old one in place.
    """

    baseline_id: str
    dt_physics_s: float
    control_rate_hz: float
    duration_s: float
    integrator_method: IntegratorMethod
    integrator_fixed_step: bool
    renormalise_quaternion: bool
    quaternion_norm_warn_threshold: float
    float_dtype: str
    random_seed: int
    forbid_wall_clock: bool
    log_rate_hz: float
    log_fields: tuple[str, ...]


# =============================================================================
# Loader interface - signatures frozen, implementation deferred
# =============================================================================
@runtime_checkable
class ParamLoaderProtocol(Protocol):
    """The frozen shape of a parameter loader (Phase 1 contract, C1-C10).

    ``core.params.loader.ParamLoader`` is the sanctioned implementation.
    The protocol is kept separate so an alternative loader (e.g. a fixture
    loader) can be substituted in tests without weakening the contract.
    """

    def load(self, path: str | Path) -> QuadParams:
        """Read, validate and freeze a physical parameter file."""
        ...

    def from_mapping(self, mapping: Mapping[str, Any]) -> QuadParams:
        """Build a parameter set from an in-memory mapping (test injection).

        MUST run exactly the same validation as :meth:`load`, so a test can never
        bypass the contract (C8).
        """
        ...


def load_params(path: str | Path) -> QuadParams:
    """Load and validate ``configs/quad_params.yaml``.

    Thin re-export of :meth:`core.params.loader.ParamLoader.load`, kept as a
    module-level function because it is the frozen public entry point (C1).
    """
    from core.params.loader import ParamLoader

    return ParamLoader().load(path)


def load_simulation_params(path: str | Path) -> SimulationParams:
    """Load and validate ``configs/simulation_params.yaml``.

    Thin re-export of :meth:`core.params.loader.ParamLoader.load_simulation_params`.
    """
    from core.params.loader import ParamLoader

    return ParamLoader().load_simulation_params(path)
