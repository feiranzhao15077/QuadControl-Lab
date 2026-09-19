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
    """``control.limits`` - limits that do **not** belong to a specific control loop.

    SCOPE CHANGE (Phase 3B-3a / schema 2.3.0, decision D-043): ``max_tilt_rad`` used
    to live here and has **moved** to :class:`AttitudeControlParams`, because it is a
    command-shaping limit *applied by the attitude loop*. Keeping a copy here would
    create a second source of truth for one physical limit, which
    ``docs/parameter_management.md`` §6 forbids.

    ``max_thrust_N`` is typed optional: it bounds the *collective thrust* channel,
    which belongs to the outer loop (``controllers/position``, Phase 4) and the
    allocator's feasible set. No design document freezes it yet, so ``null`` remains
    the honest representation (CL-1) rather than an invented number.
    """

    max_thrust_N: float | None


@dataclass(frozen=True, slots=True)
class RateControlParams:
    """``control.rate`` - the inner-loop rate controller (Phase 3B-1, D-040/D-039).

    IMPLEMENTED AS A TYPED GROUP, NOT A GENERIC MAPPING (schema 2.3.0)
    ------------------------------------------------------------------
    Until schema 2.2.0 this group was ``Mapping[str, float] | None``. That shape
    could not carry the two feedforward switches of ruling **D-039**
    (``enable_rate_ff`` / ``enable_gyro_ff`` are booleans) without coercing them to
    ``0.0``/``1.0``, which would have made "switch off" indistinguishable from a
    legitimate zero gain. Both switches are therefore typed ``bool`` here and are
    **never** mixed into the numeric gains.

    UNITS (all dimensionless or SI; angles are radians - ``parameter_management.md``
    §4.1). The gains are expressed in the **reference-angular-acceleration** form
    frozen by ``docs/control/rate_controller_design.md`` (formula RC-U4'):
    the controller computes ``u = Kp*e_w + Ki*xi - Kd*wdot`` in rad/s^2, so

    * ``kp_rate_*`` : 1/s      (rate error [rad/s] -> angular acceleration [rad/s^2])
    * ``ki_rate_*`` : 1/s^2    (integral of the rate error [rad] -> rad/s^2)
    * ``kd_rate_*`` : dimensionless

    AXIS ORDER is frozen to ``x`` -> roll, ``y`` -> pitch, ``z`` -> yaw
    (``docs/theory/coordinate_convention.md``). The axes are configured
    **independently** (ruling D-040): roll and pitch are expected to share a value by
    the X-frame symmetry (CF-1/CF-13), but that is a *verifiable property of the
    numbers* (validation item R1-V-04), not something the data structure enforces.

    ``integral_limit_body_rad`` bounds the integral state ``xi`` as a numerical
    protection. It is **not** the anti-windup mechanism: that is the saturation-aware
    gate driven by ``AllocationFeedback`` (rulings D-034/D-028,
    ``rate_controller_design.md`` RC-AW1 and RC-I7).
    """

    kp_rate_roll: float
    kp_rate_pitch: float
    kp_rate_yaw: float
    ki_rate_roll: float
    ki_rate_pitch: float
    ki_rate_yaw: float
    kd_rate_roll: float
    kd_rate_pitch: float
    kd_rate_yaw: float
    integral_limit_body_rad: float
    u_max_body_radps2: float
    torque_limit_body_Nm: float
    enable_rate_ff: bool
    enable_gyro_ff: bool


@dataclass(frozen=True, slots=True)
class AttitudeControlParams:
    """``control.attitude`` - the attitude loop (Phase 3B-2, D-040/D-041/D-043).

    The loop is frozen as **proportional + feedforward, with no integral and no
    derivative term** (ruling D-036 and ``attitude_controller_design.md`` AT-21):
    damping is produced by the rate loop, so a second rate-feedback path here would
    double-damp the cascade and make the tuning unattributable. A ``ki_att_*`` or
    ``kd_att_*`` key therefore deliberately does **not** exist.

    UNITS. ``e_att`` from formula AC-7b is ``e_att = 2*vec(q_e)``, which is
    dimensionless but numerically equal to radians for small errors, so

    * ``kp_att_*`` : 1/s  (attitude error [rad] -> reference rate [rad/s])

    LIMITS (ruling D-043):

    * ``max_tilt_rad`` - upper bound on the **tilt** component of the attitude error
      (the ``x_b``/``y_b`` part of ``e_att``), expressed as an angle and converted by
      the controller to ``2*sin(theta_max/2)`` at configuration-injection time
      (AT-C4a). The converted value is a **derived quantity and is not stored**.
    * ``max_yaw_rate_radps`` - upper bound on the commanded yaw rate (the ``z_b``
      channel), which is shaped separately from tilt because a tilt error changes the
      thrust-vector direction while a yaw error does not (AT-C4b).

    The unit suffix on ``max_yaw_rate_radps`` follows the "unit suffix in the key
    name" discipline of ``parameter_management.md`` §4.1.
    """

    kp_att_roll: float
    kp_att_pitch: float
    kp_att_yaw: float
    max_tilt_rad: float
    max_yaw_rate_radps: float


@dataclass(frozen=True, slots=True)
class AltitudeControlParams:
    """``control.altitude`` - outer-loop altitude channel (Phase 4-4, D-060).

    Owned by ``controllers/position`` (ruling **CF-7**: there is no separate
    ``controllers/altitude`` package). Frozen by the Phase 4-1/4-2/4-3 designs
    (D-057 / D-058 / D-059).

    UNITS - the outer loop's gains are NOT frequencies
    --------------------------------------------------
    A rate or attitude gain is 1/s because its error is already a rate. An outer-loop
    gain maps a *position* error to an *acceleration*, so it is **1/s^2**
    (``docs/control/phase4_parameter_assembly_design.md`` §1, ``P4-3-D1``):

    * ``kp_altitude``            : 1/s^2  (m       -> m/s^2)
    * ``kd_altitude``            : 1/s    (m/s     -> m/s^2)
    * ``ratio_ki_altitude``      : dimensionless, ``ki = ratio_ki * kp``
    * ``a_max_up_mps2``          : m/s^2
    * ``ratio_max_down_altitude``: dimensionless, ``a_max_down = ratio * g``
    * ``integral_limit_altitude_m`` : m*s (NOT m: the integral is of a position error)

    WHY ``ki`` IS DERIVED RATHER THAN STORED (D-059 §2.4)
    ----------------------------------------------------
    An explicit ``ki_altitude`` key would collide with **CL-4**, which requires every
    ``ki_*`` to be *strictly positive*: a pure-PD outer loop (``ki = 0``) would then be
    inexpressible in YAML without relaxing a Phase 3B ruling. Exposing only the
    dimensionless ratio keeps ``ki`` a **derived** quantity, so CL-4's zero-gain check
    does not apply and "integral switched off" is expressible with no Phase 3B change.
    The physical basis is that the integral pole's *relative* position (``ki/kp``) is
    what actually gets designed (the same idea as D-051 freezing ``kp_att`` by ratio).
    The ratio is therefore a legitimate **0**; the assembly layer performs the
    multiplication and this module never sees a ``ki``.

    ``ratio_max_down_altitude`` AND THE PHYSICAL FLOOR
    --------------------------------------------------
    Formula ``P4-FV9`` fixes a physical floor on the descent side: thrust cannot be
    negative, so the achievable downward acceleration cannot exceed free fall, i.e.
    ``a_max_down <= g``. Storing an absolute ``a_max_down_mps2`` would let a value above
    that floor be written down - a parameter that can **never take effect**, which is
    exactly the "silently dead limit" that CL-5 exists to prevent. The ratio form makes
    the constraint structural: any legal value in ``(0, 1]`` satisfies it.

    The cross-group capability bound ``a_max_up_mps2 <= max_thrust_N / m - g`` is
    checked by the loader (see ``docs/parameter_management.md`` rule V15) because it
    needs ``body.mass_kg`` and ``control.limits.max_thrust_N``.
    """

    kp_altitude: float
    kd_altitude: float
    ratio_ki_altitude: float
    a_max_up_mps2: float
    ratio_max_down_altitude: float
    integral_limit_altitude_m: float


@dataclass(frozen=True, slots=True)
class PositionControlParams:
    """``control.position`` - outer-loop horizontal channels (Phase 4-4, D-060).

    Same unit and derivation discipline as :class:`AltitudeControlParams`: ``kp`` is
    1/s^2, ``kd`` is 1/s, and the integral is supplied as a dimensionless ratio so that
    a pure-PD position loop remains expressible under CL-4.

    THE VERTICAL CHANNEL IS NOT DUPLICATED HERE
    -------------------------------------------
    Only the two horizontal axes live in this group. The vertical channel belongs to
    ``control.altitude`` (``P4-PO-1``), and ``docs/control/phase4_parameter_assembly_design.md``
    §3.3 states explicitly that no ``_z`` key may appear here. A copy would be a second
    source of truth for one loop.

    NO HORIZONTAL ACCELERATION BOUND IS STORED
    ------------------------------------------
    ``a_xy,max`` is *derived* per step from ``theta_max`` and the current vertical force
    (formula ``P4-FV4``), so there is deliberately no ``a_max_horizontal_mps2`` key: a
    stored bound could contradict the tilt bound, and the tilt bound is the one the
    attitude loop actually enforces.

    ``x``/``y`` ARE STRUCTURALLY INDEPENDENT BUT NUMERICALLY ONE PAIR
    ----------------------------------------------------------------
    The X airframe is symmetric and ``Ixx == Iyy``, so the design retains a single pair
    of gains. Should per-axis tuning ever be justified, this class grows explicit
    ``_x``/``_y`` fields; it is not split now because nothing supports the distinction
    (D-059 §3.3, tracked as ``P4-2-O-2``).
    """

    kp_position: float
    kd_position: float
    ratio_ki_position: float
    integral_limit_position_m: float


@dataclass(frozen=True, slots=True)
class ControlParams:
    """``control`` - control-design parameters (tuning results, not vehicle properties).

    WHY THEY LIVE IN ``quad_params.yaml`` AND NOT IN ``simulation_params.yaml``
    -------------------------------------------------------------------------
    Rulings D-011/D-023 separate the two files by *nature*, not by whether a quantity
    happens to carry a time dimension:

    * ``simulation_params.yaml`` holds **numerical-method** choices - step size,
      integrator, seed, float dtype, logging, quaternion renormalisation;
    * ``control.*`` holds **control-design** choices - gains, limits, feedforward
      switches.

    A bandwidth or a gain is not a property of the solver, so moving it into the
    simulation file would make "the model changed" and "the tuning changed"
    indistinguishable. Ruling D-032 Q-2 states this explicitly for the reference
    model, and AC-37 generalises it. Check V14 enforces the split mechanically.

    OPTIONALITY. The four numeric groups became **required** when the schema moved to
    2.3.0 - the Phase 3B-1/3B-2 designs are frozen, so "no rate/attitude controller
    configured" is no longer a legitimate state and a ``null`` rate or attitude group
    is a hard error (V1). ``altitude`` / ``position`` stay optional because those
    loops are simply not designed yet (Phase 4); ``limits.max_thrust_N`` stays
    optional for the same reason. Leaving them ``None`` is the honest representation;
    inventing placeholder gains would be worse than leaving them absent (CL-1).
    """

    rate: RateControlParams | None
    attitude: AttitudeControlParams | None
    altitude: AltitudeControlParams | None
    position: PositionControlParams | None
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
