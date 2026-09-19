"""``AltitudeController`` - the outer loop's altitude-only entry point (Phase 4-5).

Implemented from ``docs/control/phase4_outer_controller_design.md`` §8 (D-058). Owned by
``controllers/position`` because ruling **CF-7** puts altitude there; there is no
``controllers/altitude`` package.

WHAT THIS CONTROLLER IS
-----------------------
The shared vertical channel (``channels.VerticalChannel``) plus the shared composition
layer, with the horizontal demand identically zero. It is therefore a **restriction** of
:class:`~controllers.position.controller.PositionController` rather than a reimplementation
of it - ``P4-CP-2`` proves the two agree exactly when the position loop is given a
horizontal reference equal to the current horizontal state.

Because the horizontal channels are absent, ``theta`` is always 0 and the thrust magnitude
is simply the vertical force: no ``1/cos`` factor appears, and it does not need to, since
it degenerates to 1 at zero tilt.

WHAT IT DOES NOT DO
-------------------
* No ``AllocationFeedback`` parameter - anti-windup is conditional integration on this
  loop's own saturation flag (Phase 4-5 constraint ⑥).
* No file access, no ``ParamLoader``, no ``core.dynamics`` import (D-038 / rule A4).
* No trajectory planning and no estimation; the reference arrives from the caller.
* It never writes to ``QuadState`` (``P4-B-5``).
"""

from __future__ import annotations

import numpy as np

from controllers.position.channels import (
    EPSILON_FORCE_N,
    CompositionConfig,
    VerticalChannel,
    VerticalChannelConfig,
    compose_force_vector,
)
from controllers.position.orientation import reference_attitude_quaternion
from controllers.reference import (
    AltitudeReference,
    AttitudeReference,
    ControlSaturationFlag,
    OuterLoopCommand,
    OuterLoopStatus,
)
from core.state import QuadState

__all__ = ["AltitudeController"]


class AltitudeController:
    """Altitude channel: ``QuadState`` + ``AltitudeReference`` -> ``OuterLoopCommand``.

    Construction is injection only: the caller supplies the gains, the plant constants
    and the control period. Nothing is read from disk.
    """

    def __init__(
        self,
        *,
        config: VerticalChannelConfig,
        composition: CompositionConfig,
        dt_s: float,
        max_thrust_N: float | None = None,
    ) -> None:
        if not np.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be positive and finite")
        if max_thrust_N is not None and max_thrust_N <= 0.0:
            raise ValueError("max_thrust_N must be > 0 when configured")
        self._channel = VerticalChannel(config, gravity_mps2=composition.gravity_mps2)
        self._composition = composition
        self._dt_s = float(dt_s)
        self._max_thrust_N = max_thrust_N
        self._step_count = 0
        self._flags: tuple[ControlSaturationFlag, ...] = ()
        self._last_status: OuterLoopStatus | None = None

    # ------------------------------------------------------------------ public
    def update(self, *, state: QuadState, reference: AltitudeReference) -> OuterLoopCommand:
        """One control cycle. Returns the thrust command and its attitude reference.

        The returned :class:`AttitudeReference` is the *vertical* attitude (level, with
        the requested heading) because there is no horizontal demand to tilt for; the
        heading still comes straight from the reference, so ``yaw_ref`` is honoured
        exactly even in the zero-thrust degenerate case (``P4-ZT-3``).
        """
        flags: list[ControlSaturationFlag] = []

        # --- vertical channel (shared) -------------------------------------
        position_error = float(reference.altitude_ref_m) - float(state.position_world_m[2])
        climb_ref = (
            0.0 if reference.climb_rate_ref_mps is None else float(reference.climb_rate_ref_mps)
        )
        velocity_error = climb_ref - float(state.velocity_world_mps[2])
        acceleration_ref = (
            0.0
            if reference.acceleration_ref_mps2 is None
            else float(reference.acceleration_ref_mps2)
        )

        step = self._channel.update(
            position_error_m=position_error,
            velocity_error_mps=velocity_error,
            acceleration_ref_mps2=acceleration_ref,
            dt_s=self._dt_s,
        )
        if step.saturated:
            flags.append(ControlSaturationFlag.VERTICAL_ACCEL_LIMIT)
        if self._channel.gate == 0.0:
            flags.append(ControlSaturationFlag.INTEGRAL_FROZEN_VERTICAL)
        if step.integral_projected:
            flags.append(ControlSaturationFlag.INTEGRAL_PROJECTED)

        # --- composition (shared) ------------------------------------------
        # Horizontal demand is identically zero, so no tilt allowance is needed: F_h = 0
        # satisfies the tilt bound for any F_z.
        acceleration_cmd = np.array([0.0, 0.0, step.acceleration_cmd_mps2], dtype=float)
        composition = compose_force_vector(
            acceleration_cmd_world_mps2=acceleration_cmd,
            config=self._composition,
            horizontal_limit_N=None,
            max_thrust_N=self._max_thrust_N,
        )
        if composition.thrust_limited:
            flags.append(ControlSaturationFlag.THRUST_LIMIT)
        elif self._max_thrust_N is None:
            flags.append(ControlSaturationFlag.THRUST_BOUND_UNCONFIGURED)
        if composition.degenerate:
            flags.append(ControlSaturationFlag.THRUST_DIRECTION_DEGENERATE)

        # --- attitude reference --------------------------------------------
        # Zero feedforward by an explicit zero vector rather than None, so "this loop
        # really did decide to supply no rate feedforward" is visible in a log
        # (P4-AT-6). The reference is never differentiated (RC-U10).
        quaternion = reference_attitude_quaternion(
            composition.force_world_N,
            float(reference.yaw_ref_rad),
            epsilon_N=EPSILON_FORCE_N,
        )
        attitude_reference = AttitudeReference(
            q_ref_wb=quaternion,
            omega_ref_ff_body_radps=np.zeros(3, dtype=float),
            alpha_ref_body_radps2=np.zeros(3, dtype=float),
        )

        self._flags = tuple(flags)
        self._step_count += 1
        self._last_status = OuterLoopStatus(
            step_count=self._step_count,
            acceleration_cmd_world_mps2=acceleration_cmd,
            required_force_world_N=composition.force_world_N,
            thrust_direction_world=composition.force_world_N
            / max(float(np.linalg.norm(composition.force_world_N)), EPSILON_FORCE_N),
            total_thrust_N=composition.total_thrust_N,
            accumulation_gate_vertical=self._channel.gate,
            accumulation_gate_horizontal=1.0,
            integral_vertical=self._channel.integral,
            integral_horizontal=np.zeros(3, dtype=float),
            saturated=self._flags,
        )

        return OuterLoopCommand(
            attitude_reference=attitude_reference,
            total_thrust_N=composition.total_thrust_N,
        )

    def status(self) -> OuterLoopStatus:
        """Read-only snapshot of the last completed cycle."""
        if self._last_status is None:
            return OuterLoopStatus(
                step_count=0,
                acceleration_cmd_world_mps2=np.zeros(3, dtype=float),
                required_force_world_N=np.zeros(3, dtype=float),
                thrust_direction_world=np.array([0.0, 0.0, 1.0], dtype=float),
                total_thrust_N=0.0,
                accumulation_gate_vertical=1.0,
                accumulation_gate_horizontal=1.0,
                integral_vertical=0.0,
                integral_horizontal=np.zeros(3, dtype=float),
            )
        return self._last_status

    def reset(self) -> None:
        """Clear the integral state.

        Explicit only (RC-I5 discipline). The step counter is **not** cleared: it indexes
        the log, and rewinding it would make two different cycles share an index.
        """
        self._channel.reset()
        self._flags = ()

    @property
    def dt_s(self) -> float:
        """The control period this loop was constructed with (read-only)."""
        return self._dt_s

    @property
    def step_count(self) -> int:
        return self._step_count
