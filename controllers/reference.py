"""The controller reference / feedback objects frozen by Phase 3A and 3B.

Two contracts live here, both of them *between* controllers (or between the
mixer and a controller), so neither belongs to a single loop's implementation:

``AllocationFeedback``
    The anti-windup channel from ``core/mixer`` to ``controllers/rate``. Frozen by
    ruling **D-034** (fields) and D-028/AS-5 (semantics); the six fields are a
    minimal, non-trimmable set. ``docs/theory/mixer_model.md`` §6.5.2 states the
    *semantics* (``allocation_ok`` freezes integration) and
    ``docs/control/rate_controller_design.md`` §6 fixes the signature.

``AttitudeCommand``
    The attitude loop's output and the rate loop's reference input. Frozen by
    ruling **D-041**: exactly ``omega_ref_body_radps`` (required) and
    ``alpha_ref_body_radps2`` (optional, absent means explicit zero). It carries
    **no** ``Wrench`` field - the earlier ``w_ff`` wording was deleted by D-042,
    because thrust feedforward belongs to the outer loop (Phase 4) and the
    gyroscopic term belongs to the rate loop (D-039).

WHY THESE ARE FROZEN DATA CLASSES RATHER THAN TUPLES
----------------------------------------------------
Both objects are consumed by name in tests and logs (``requested_wrench`` vs
``achieved_wrench`` is exactly the distinction FP-3 turns on), and a positional
tuple would make the two easy to transpose silently. They are frozen so a
consumer cannot mutate the mixer's report or another loop's command.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:  # pragma: no cover - typing only, no runtime dependency
    from core.mixer import AllocationFailure, AllocationResult

__all__ = [
    "AllocationFeedback",
    "AltitudeReference",
    "AttitudeCommand",
    "AttitudeReference",
    "ControlSaturationFlag",
    "OuterLoopCommand",
    "OuterLoopStatus",
    "PositionReference",
]

#: Number of body axes; every vector here is Body FLU ``[x, y, z]``.
VECTOR_SIZE = 3
#: Quaternion storage length, scalar-first ``[w, x, y, z]`` (C-12).
QUATERNION_SIZE = 4


@dataclass(frozen=True, slots=True)
class AllocationFeedback:
    """What the allocator reported about the **previous** control step (D-034).

    TIMING. The controller at step ``k`` consumes the allocation of step ``k-1``
    (AC-22 / formula X-25). The reference implementation of that timing is the
    driver's job; this object only carries the report.

    FIELD SEMANTICS (frozen):
    * ``allocation_ok`` - ``True`` iff the mixer returned an ``AllocationResult``.
      This is the ONLY signal that decides whether integration may proceed.
    * ``alpha`` - the SA-3 global scale factor of formula X-22. ``1.0`` means the
      request was realised as given. On failure this field carries ``1.0`` and is
      **meaningless**: success must be decided by ``allocation_ok``, never by
      testing ``alpha``. (``AllocationFailure`` has no ``alpha`` attribute at all,
      by ruling AS-4, so there is nothing to copy.)
    * ``requested_wrench`` - what was asked for, returned unchanged.
    * ``achieved_wrench`` - ``A @ n`` when successful, ``None`` on failure. It is
      deliberately ``None`` rather than a zero wrench: a zero vector would be
      indistinguishable from "the allocator delivered nothing", i.e. a silent
      downgrade (NF-1).
    * ``failure_reason`` - the ``AllocationFailureReason`` value, or ``None``. It
      is recorded for the log and for the status query; it must NEVER become a
      branch in the control law (RC-AW0).
    * ``step_index`` - the simulation step the allocation belongs to. Wall-clock
      time is forbidden platform-wide (``forbid_wall_clock``).
    """

    allocation_ok: bool
    alpha: float
    requested_wrench: object
    achieved_wrench: object | None
    failure_reason: str | None
    step_index: int

    @classmethod
    def from_result(
        cls, result: AllocationResult | AllocationFailure, *, step_index: int
    ) -> AllocationFeedback:
        """Build the feedback object from either allocation outcome.

        The union type is preserved on the way in (AS-4: the allocator never
        returns a bare ``n``), and the two branches are distinguished with
        ``isinstance`` on the public classes rather than by duck-typing, so a
        future third outcome cannot be silently treated as a success.

        Importing ``core.mixer`` inside the function keeps this module free of a
        runtime dependency on the physics kernel while still refusing to guess:
        the type check is exact.
        """
        from core.mixer import AllocationResult

        if isinstance(result, AllocationResult):
            return cls(
                allocation_ok=True,
                alpha=float(result.alpha),
                requested_wrench=result.requested_wrench,
                achieved_wrench=result.achieved_wrench,
                failure_reason=None,
                step_index=int(step_index),
            )
        return cls(
            allocation_ok=False,
            alpha=1.0,
            requested_wrench=result.requested_wrench,
            achieved_wrench=None,
            failure_reason=str(result.failure_reason),
            step_index=int(step_index),
        )


@dataclass(frozen=True, slots=True)
class AttitudeCommand:
    """The attitude loop's output: a reference rate plus an optional acceleration
    feedforward (ruling D-041 / formula AT-I1).

    ``omega_ref_body_radps``
        Desired body angular velocity, rad/s, Body FLU. This is the "body axis
        angular velocity of the reference frame" of RC-E2/AT-29, i.e. exactly the
        quantity the rate loop subtracts in its error ``e_w = omega_ref - omega``.
        It is **required**: a reference that is absent is not a reference.

    ``alpha_ref_body_radps2``
        Optional desired body angular acceleration, rad/s^2, Body FLU. Absent
        means **explicit zero** (RC-FF3/AT-24) - never "reuse the last value".

    The object carries no ``Wrench`` field on purpose (D-042): ``T`` belongs to
    the outer loop and the gyroscopic feedforward belongs to the rate loop, so an
    attitude command that could write a wrench would let two loops own one field.
    """

    omega_ref_body_radps: np.ndarray
    alpha_ref_body_radps2: np.ndarray | None = None

    def __post_init__(self) -> None:
        for name, value, optional in (
            ("omega_ref_body_radps", self.omega_ref_body_radps, False),
            ("alpha_ref_body_radps2", self.alpha_ref_body_radps2, True),
        ):
            if value is None:
                if optional:
                    continue
                raise ValueError(f"{name} is required (D-041/AT-I1)")
            array = np.asarray(value, dtype=float)
            if array.shape != (VECTOR_SIZE,):
                raise ValueError(
                    f"{name} must have shape ({VECTOR_SIZE},) in Body FLU, got {array.shape}"
                )
            if not np.all(np.isfinite(array)):
                raise ValueError(f"{name} contains a non-finite component")
            frozen = np.array(array, dtype=float, copy=True)
            frozen.setflags(write=False)
            object.__setattr__(self, name, frozen)

    @property
    def has_alpha_ff(self) -> bool:
        """Whether an acceleration feedforward was supplied (AT-24)."""
        return self.alpha_ref_body_radps2 is not None


@dataclass(frozen=True, slots=True)
class AttitudeReference:
    """What the attitude loop is asked to track (Phase 3A §3.2 / AT-I4).

    This is the **input** counterpart of :class:`AttitudeCommand`, and the two are
    separate types on purpose. They carry the same rate/acceleration pair, but the
    quaternion belongs only to the reference: emitting it from the attitude loop
    would suggest the loop returns an attitude, which it does not - it returns a
    rate reference for the rate loop (AT-C3).

    ``q_ref_wb``
        Desired attitude, ``body_ref -> world``, scalar-first unit quaternion
        (AC-6). Required: a reference without an attitude is not a reference.
    ``omega_ref_ff_body_radps``
        Optional angular velocity feedforward, rad/s, Body FLU - the reference
        trajectory's own body rate (AT-23). Absent means explicit zero.
    ``alpha_ref_body_radps2``
        Optional angular acceleration feedforward, rad/s^2, Body FLU. Absent means
        explicit zero and the loop still returns an explicit zero vector (AT-24).
    """

    q_ref_wb: np.ndarray
    omega_ref_ff_body_radps: np.ndarray | None = None
    alpha_ref_body_radps2: np.ndarray | None = None

    def __post_init__(self) -> None:
        array = np.asarray(self.q_ref_wb, dtype=float).reshape(-1)
        if array.shape != (QUATERNION_SIZE,):
            raise ValueError(
                f"q_ref_wb must have {QUATERNION_SIZE} components, scalar-first (C-12)"
            )
        if not np.all(np.isfinite(array)):
            raise ValueError("q_ref_wb contains a non-finite component")
        if float(np.linalg.norm(array)) <= 0.0:
            raise ValueError("q_ref_wb has zero norm: no attitude can be recovered (C-13)")
        frozen_q = np.array(array, dtype=float, copy=True)
        frozen_q.setflags(write=False)
        object.__setattr__(self, "q_ref_wb", frozen_q)

        for name, value in (
            ("omega_ref_ff_body_radps", self.omega_ref_ff_body_radps),
            ("alpha_ref_body_radps2", self.alpha_ref_body_radps2),
        ):
            if value is None:
                continue
            vector = np.asarray(value, dtype=float)
            if vector.shape != (VECTOR_SIZE,):
                raise ValueError(f"{name} must have shape ({VECTOR_SIZE},) in Body FLU")
            if not np.all(np.isfinite(vector)):
                raise ValueError(f"{name} contains a non-finite component")
            frozen = np.array(vector, dtype=float, copy=True)
            frozen.setflags(write=False)
            object.__setattr__(self, name, frozen)


def _freeze_reference_vector(value: object, name: str) -> np.ndarray:
    """Validate and freeze a finite ``(3,)`` World-frame vector (shared by P4-I-*)."""
    array = np.asarray(value, dtype=float).reshape(-1)
    if array.shape != (VECTOR_SIZE,):
        raise ValueError(f"{name} must have shape ({VECTOR_SIZE},) in World ENU, got {array.shape}")
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} contains a non-finite component")
    frozen = np.array(array, dtype=float, copy=True)
    frozen.setflags(write=False)
    return frozen


def _freeze_optional_reference_vector(value: object, name: str) -> np.ndarray | None:
    """Freeze an optional vector; ``None`` stays ``None`` and means **explicit zero**."""
    if value is None:
        return None
    return _freeze_reference_vector(value, name)


@dataclass(frozen=True, slots=True)
class PositionReference:
    """What the position loop is asked to track (D-056 ``P4-I-1``).

    ``(position_ref_world_m, yaw_ref_rad)`` **is** the ``[p_ref, psi_ref]`` form that
    ``state_definition.md`` SD-1 records, which is why yaw sits here rather than inside
    the position error: heading is an **independent degree of freedom**, not something
    the horizontal channels can correct.

    ``p_ref`` is required - a reference without a position is not a reference - while
    the velocity and acceleration feeds are optional and, when absent, mean **explicit
    zero**, never "reuse the previous value" (``P4-I-1.2``).
    """

    position_ref_world_m: np.ndarray
    yaw_ref_rad: float
    velocity_ref_world_mps: np.ndarray | None = None
    acceleration_ref_world_mps2: np.ndarray | None = None

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "position_ref_world_m",
            _freeze_reference_vector(self.position_ref_world_m, "position_ref_world_m"),
        )
        object.__setattr__(
            self,
            "velocity_ref_world_mps",
            _freeze_optional_reference_vector(
                self.velocity_ref_world_mps, "velocity_ref_world_mps"
            ),
        )
        object.__setattr__(
            self,
            "acceleration_ref_world_mps2",
            _freeze_optional_reference_vector(
                self.acceleration_ref_world_mps2, "acceleration_ref_world_mps2"
            ),
        )
        yaw = float(self.yaw_ref_rad)
        if not np.isfinite(yaw):
            raise ValueError("yaw_ref_rad must be finite")
        # Deliberately NO range bound: yaw is periodic, so +/-pi are equally valid and
        # wrapping is the caller's business.
        object.__setattr__(self, "yaw_ref_rad", yaw)


@dataclass(frozen=True, slots=True)
class AltitudeReference:
    """What the altitude loop is asked to track (D-056 ``P4-I-2``).

    ``yaw_ref_rad`` is **required** (Phase 4-3 ruling ``P4-2-O-8``): the outer loop must
    return an :class:`OuterLoopCommand` carrying an :class:`AttitudeReference`, and that
    quaternion needs a heading. Without it the only option would be assuming
    ``psi_ref = 0``, silently pinning a reference degree of freedom.

    Horizontal fields are deliberately **absent**. If this type carried them it would be
    interchangeable with :class:`PositionReference` and ``AltitudeController`` would be
    redundant; the value of keeping two types is that this one **cannot** express a
    horizontal demand.
    """

    altitude_ref_m: float
    yaw_ref_rad: float
    climb_rate_ref_mps: float | None = None
    acceleration_ref_mps2: float | None = None

    def __post_init__(self) -> None:
        for name in ("altitude_ref_m", "yaw_ref_rad"):
            value = float(getattr(self, name))
            if not np.isfinite(value):
                raise ValueError(f"{name} must be finite")
            object.__setattr__(self, name, value)
        for name in ("climb_rate_ref_mps", "acceleration_ref_mps2"):
            value = getattr(self, name)
            if value is None:
                continue
            number = float(value)
            if not np.isfinite(number):
                raise ValueError(f"{name} must be finite")
            object.__setattr__(self, name, number)


class ControlSaturationFlag(StrEnum):
    """What the **outer loop** limited or degraded on one cycle (D-060 §5.5).

    Deliberately separate from ``AttitudeSaturationFlag`` / ``SaturationFlag``: those
    report the inner loops. An outer-loop saturation and an allocation failure are two
    independent events and a log must be able to tell them apart (``P4-T-3.4``).
    """

    #: ``a_max_up_mps2`` or ``ratio_max_down_altitude * g`` clipped the vertical command.
    VERTICAL_ACCEL_LIMIT = "VERTICAL_ACCEL_LIMIT"
    #: The tilt bound scaled the horizontal command (direction preserved).
    HORIZONTAL_ACCEL_LIMIT = "HORIZONTAL_ACCEL_LIMIT"
    #: ``max_thrust_N`` clipped the commanded thrust magnitude.
    THRUST_LIMIT = "THRUST_LIMIT"
    #: ``max_thrust_N`` is ``null``, so amplitude saturation is unavailable (CL-1).
    THRUST_BOUND_UNCONFIGURED = "THRUST_BOUND_UNCONFIGURED"
    #: ``F_z <= eps_F``: the thrust direction is undefined (``P4-ZT``).
    THRUST_DIRECTION_DEGENERATE = "THRUST_DIRECTION_DEGENERATE"
    #: The integral-state magnitude projection engaged (numerical guard, not anti-windup).
    INTEGRAL_PROJECTED = "INTEGRAL_PROJECTED"
    #: Conditional integration froze the vertical integral this cycle.
    INTEGRAL_FROZEN_VERTICAL = "INTEGRAL_FROZEN_VERTICAL"
    #: Conditional integration froze the horizontal integral this cycle.
    INTEGRAL_FROZEN_HORIZONTAL = "INTEGRAL_FROZEN_HORIZONTAL"


@dataclass(frozen=True, slots=True)
class OuterLoopCommand:
    """The outer loop's **only** output, as one atomic decision (D-056 ``P4-I-3``).

    ``total_thrust_N`` and ``attitude_reference`` are delivered together because they
    jointly form the commanded force vector ``F_w = T * R_wb(q_ref) * z_b``. Splitting
    them would let a caller pair "last cycle's direction" with "this cycle's magnitude".

    ``total_thrust_N`` is a **magnitude**, hence non-negative by construction, and acts
    along ``+z_b`` - the same convention as ``core.mixer.Wrench``. It deliberately
    carries no torque: torque belongs to the rate loop (D-041).
    """

    attitude_reference: AttitudeReference
    total_thrust_N: float

    def __post_init__(self) -> None:
        thrust = float(self.total_thrust_N)
        if not np.isfinite(thrust):
            raise ValueError("total_thrust_N must be finite")
        if thrust < 0.0:
            # A negative value would mean a pulling actuator, which this platform does
            # not have. Clipping it silently would hide a sign error, so it is refused
            # (D-056 ``P4-F-2``).
            raise ValueError(
                f"total_thrust_N must be >= 0 (it is a force magnitude along +z_b), got {thrust!r}"
            )
        object.__setattr__(self, "total_thrust_N", thrust)


@dataclass(frozen=True, slots=True)
class OuterLoopStatus:
    """Read-only snapshot of one outer-loop cycle (D-060 §5.5).

    Exists so a log can distinguish the four failures that look similar on a plot:
    vertical saturation, tilt saturation, thrust saturation, and the zero-thrust
    degeneracy. ``saturated`` is the union view; the individual flags carry the reason.
    """

    step_count: int
    acceleration_cmd_world_mps2: np.ndarray
    required_force_world_N: np.ndarray
    thrust_direction_world: np.ndarray
    total_thrust_N: float
    accumulation_gate_vertical: float
    accumulation_gate_horizontal: float
    integral_vertical: float
    integral_horizontal: np.ndarray
    saturated: tuple[ControlSaturationFlag, ...] = field(default_factory=tuple)

    def __post_init__(self) -> None:
        for name in (
            "acceleration_cmd_world_mps2",
            "required_force_world_N",
            "thrust_direction_world",
            "integral_horizontal",
        ):
            frozen = np.array(np.asarray(getattr(self, name), dtype=float), dtype=float, copy=True)
            frozen.setflags(write=False)
            object.__setattr__(self, name, frozen)
