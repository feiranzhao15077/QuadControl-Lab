"""The outer loop's shared mathematics: vertical channel, force vector, composition.

Frozen by ``docs/control/phase4_outer_loop_design.md`` (D-057), the controller-level
rules of ``docs/control/phase4_outer_controller_design.md`` (D-058) and the parameter
system of ``docs/control/phase4_parameter_assembly_design.md`` (D-059).

WHY THIS MODULE EXISTS AT ALL
-----------------------------
``AltitudeController`` and ``PositionController`` share the vertical channel and the
whole composition layer. That sharing is not a style preference: ``P4-CP-2`` proves the
altitude loop is a *restriction* of the position loop to zero horizontal error, and the
proof only holds while there is exactly **one** implementation of the shared part. Two
copies would be free to drift, and a drift would silently invalidate the equivalence the
design claims.

WHAT IT DELIBERATELY DOES NOT DO
--------------------------------
* It holds no configuration *source*: values arrive already injected (D-038 / rule A7).
* It never reads ``AllocationFeedback``. Anti-windup here is conditional integration
  judged from the loop's **own** saturation flags (Phase 4-5 constraint ⑥).
* It computes no rotor command and never touches the mixer.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

__all__ = [
    "CompositionConfig",
    "ForceComposition",
    "VerticalChannel",
    "VerticalChannelConfig",
    "VerticalStep",
    "compose_force_vector",
    "horizontal_limit_from_tilt",
]

#: Numerical threshold below which the vertical force is treated as degenerate. This is
#: an **implementation constant**, not a design parameter: a comparison tolerance of the
#: same kind as the rate loop's ``epsilon_alpha`` (CL-8), so it does not belong in
#: ``quad_params.yaml`` (D-059 §6.4). It sits orders of magnitude below the hover thrust
#: (~9.8 N) yet well above float noise.
EPSILON_FORCE_N = 1e-9


@dataclass(frozen=True)
class VerticalChannelConfig:
    """Injected gains and bounds for the vertical channel (``control.altitude``)."""

    kp: float
    kd: float
    ratio_ki: float
    a_max_up_mps2: float
    ratio_max_down: float
    integral_limit_m_s: float

    @property
    def ki(self) -> float:
        """The integral gain, **derived** as ``ratio_ki * kp`` (D-059 §2.4).

        There is no ``ki_*`` key in the parameter file on purpose: CL-4 requires every
        ``ki_*`` to be strictly positive, so storing one would make a pure-PD outer loop
        inexpressible without relaxing a Phase 3B ruling. The ratio carries the same
        information while leaving zero a legal value.
        """
        return self.ratio_ki * self.kp


@dataclass(frozen=True)
class CompositionConfig:
    """Injected constants that turn an acceleration demand into a thrust command."""

    mass_kg: float
    gravity_mps2: float
    theta_max_rad: float

    @property
    def gravity_world_mps2(self) -> np.ndarray:
        """``g_w = [0, 0, -g]`` (World ENU, z up).

        Encapsulated so the sign convention is written once: every formula uses
        ``a - g_w``, which makes hover (``a = 0``) yield ``+m*g`` upward with no special
        case and keeps gravity feedforward in exactly one place.
        """
        return np.array([0.0, 0.0, -self.gravity_mps2], dtype=float)


@dataclass(frozen=True, slots=True)
class VerticalStep:
    """Outcome of one vertical-channel update."""

    acceleration_cmd_mps2: float
    saturated: bool
    integral_projected: bool


class VerticalChannel:
    """Vertical channel: error, PD+I, asymmetric limit, conditional integral.

    The state is exactly one float, ``xi`` (units ``m*s``), and it belongs to this
    object - nothing writes to ``QuadState`` (``P4-B-5``/AC-6②).

    No force is computed here. ``a_des,z`` is the channel's output and the force vector is
    assembled once, for all axes, in :func:`compose_force_vector`; that is what guarantees
    thrust magnitude and attitude direction come from one decision (``P4-OL-1``).
    """

    def __init__(self, config: VerticalChannelConfig, *, gravity_mps2: float) -> None:
        if config.kp <= 0.0:
            raise ValueError("kp must be > 0")
        if config.kd < 0.0:
            raise ValueError("kd must be >= 0")
        if config.ratio_ki < 0.0:
            raise ValueError("ratio_ki must be >= 0")
        if config.a_max_up_mps2 <= 0.0:
            raise ValueError("a_max_up_mps2 must be > 0")
        if not 0.0 < config.ratio_max_down <= 1.0:
            raise ValueError("ratio_max_down must lie in (0, 1]")
        if config.integral_limit_m_s <= 0.0:
            raise ValueError("integral_limit_m_s must be > 0")
        if gravity_mps2 <= 0.0:
            raise ValueError("gravity_mps2 must be > 0")

        self._config = config
        self._gravity = float(gravity_mps2)
        self._xi = 0.0
        self._gate = 1.0

    # ------------------------------------------------------------------ public
    def update(
        self,
        *,
        position_error_m: float,
        velocity_error_mps: float,
        acceleration_ref_mps2: float,
        dt_s: float,
    ) -> VerticalStep:
        """One vertical-channel cycle.

        ORDER IS LOAD-BEARING (``P4-C-6``, the same discipline as CL-6 in the rate loop):
        the output uses ``xi(k)`` and only afterwards is ``xi(k+1)`` stored. Using the
        freshly computed value would make the command depend on a state that, by the
        design's own index, belongs to the next instant - a one-step lead.
        """
        if not np.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be positive and finite")

        # The descent floor is physical, not a tuning choice: thrust cannot be negative,
        # so the vehicle can never accelerate downward faster than free fall (P4-FV9).
        lower = max(-self._config.ratio_max_down * self._gravity, -self._gravity)
        upper = self._config.a_max_up_mps2

        raw = (
            acceleration_ref_mps2
            + self._config.kp * position_error_m
            + self._config.kd * velocity_error_mps
            + self._config.ki * self._xi
        )
        limited = float(np.clip(raw, lower, upper))
        saturated = limited != raw

        # Conditional integration: freeze (never zero) while this channel is limited, so
        # a saturated channel stops winding up. Deeper layers' saturation is invisible
        # here - a recorded gap (P4-2-O-1), not an oversight.
        self._gate = 0.0 if saturated else 1.0
        projected = False
        if self._gate > 0.0:
            candidate = self._xi + dt_s * position_error_m
            clamped = float(
                np.clip(
                    candidate, -self._config.integral_limit_m_s, self._config.integral_limit_m_s
                )
            )
            projected = clamped != candidate
            self._xi = clamped

        return VerticalStep(
            acceleration_cmd_mps2=limited,
            saturated=saturated,
            integral_projected=projected,
        )

    def reset(self) -> None:
        """Clear the integral state.

        **Only** ever called explicitly, never from inside :meth:`update` - the rate
        loop's RC-I5 discipline, so that "the integral was cleared" is always an event
        someone asked for rather than something the controller did behind the log's back.
        """
        self._xi = 0.0
        self._gate = 1.0

    @property
    def integral(self) -> float:
        """Current ``xi`` (``m*s``)."""
        return self._xi

    @property
    def gate(self) -> float:
        """1.0 when the integral advanced this cycle, else 0.0."""
        return self._gate


def horizontal_limit_from_tilt(vertical_force_N: float, theta_max_rad: float) -> float:
    """Largest horizontal force allowed by the tilt bound: ``F_z * tan(theta_max)``.

    ``P4-FV4``. Derived per cycle rather than stored as a parameter, so no stored bound
    can ever contradict the tilt limit the attitude loop actually enforces.
    """
    return vertical_force_N * float(np.tan(theta_max_rad))


@dataclass(frozen=True, slots=True)
class ForceComposition:
    """The force vector plus the saturation facts the caller must report."""

    force_world_N: np.ndarray
    total_thrust_N: float
    thrust_limited: bool
    horizontal_limited: bool
    degenerate: bool


def compose_force_vector(
    *,
    acceleration_cmd_world_mps2: np.ndarray,
    config: CompositionConfig,
    horizontal_limit_N: float | None,
    max_thrust_N: float | None,
    epsilon_N: float = EPSILON_FORCE_N,
) -> ForceComposition:
    """Turn a desired acceleration into the required force and the thrust magnitude.

    ``P4-FV1``/``P4-FV2``: ``F_req_w = m * (a_des_w - g_w)``. Gravity appears only here,
    so it can never be applied twice.

    ORDER IS LOAD-BEARING (``P4-FV2``). The vertical force is known first, the horizontal
    allowance follows from it, and only then is the magnitude taken:

    1. ``F_req_w`` from the (already vertical-limited) command;
    2. if a tilt allowance is supplied, scale the **horizontal part** by magnitude -
       never per component, which would rotate the resultant and produce acceleration in
       an uncommanded direction;
    3. ``T_cmd = ||F_req_w||``, which is *why* tilting automatically demands more thrust:
       holding the same vertical force at tilt ``theta`` needs ``F_z / cos(theta)``. Any
       extra ``1/cos`` term would double-compensate.

    ``max_thrust_N = None`` means "no amplitude bound configured" (CL-1): no saturation is
    applied, and the caller reports that state rather than pretending either way.
    """
    command = np.asarray(acceleration_cmd_world_mps2, dtype=float).reshape(-1)
    if command.shape != (3,):
        raise ValueError(f"acceleration_cmd_world_mps2 must have shape (3,), got {command.shape}")

    force = config.mass_kg * (command - config.gravity_world_mps2)

    horizontal_limited = False
    if horizontal_limit_N is not None:
        horizontal = force[:2]
        magnitude = float(np.linalg.norm(horizontal))
        if magnitude > horizontal_limit_N > 0.0:
            force[:2] = horizontal * (horizontal_limit_N / magnitude)
            horizontal_limited = True

    total = float(np.linalg.norm(force))

    thrust_limited = False
    if max_thrust_N is not None and total > max_thrust_N:
        # The outer loop owns this bound (D-049); the mixer's feasibility judgement is a
        # different thing and neither may substitute for the other (FB-1).
        total = float(max_thrust_N)
        thrust_limited = True

    degenerate = float(force[2]) <= epsilon_N
    return ForceComposition(
        force_world_N=force,
        total_thrust_N=total,
        thrust_limited=thrust_limited,
        horizontal_limited=horizontal_limited,
        degenerate=degenerate,
    )
