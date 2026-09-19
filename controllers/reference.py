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

from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:  # pragma: no cover - typing only, no runtime dependency
    from core.mixer import AllocationFailure, AllocationResult

__all__ = ["AllocationFeedback", "AttitudeCommand", "AttitudeReference"]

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
