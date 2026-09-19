"""``PositionController`` - the outer loop's full 3D entry point (Phase 4-5).

Implemented from ``docs/control/phase4_outer_controller_design.md`` §7 (D-058). Owned by
``controllers/position`` together with the altitude loop (ruling **CF-7**).

STRUCTURE
---------
The **shared** vertical channel and composition layer - the same objects
``AltitudeController`` uses - plus the horizontal channels that this class adds. All
arithmetic is done in the **world** frame; the only body-frame quantity anywhere in the
outer loop is the commanded thrust direction, and that reaches the inner loops through
``q_ref_wb``.

The horizontal command is limited by **magnitude scaling**, never per component: clipping
``x`` and ``y`` independently would rotate the resultant and accelerate the vehicle in a
direction nobody asked for, which is a physical error rather than a loss of accuracy. The
same reasoning applies to the integral projection below.

WHAT IT DOES NOT DO
-------------------
* No ``AllocationFeedback`` parameter (Phase 4-5 constraint ⑥). Anti-windup is conditional
  integration on this loop's own two saturation flags.
* No file access, no ``ParamLoader``, no ``core.dynamics``, no ``core.motor`` and no
  ``core.mixer`` import (D-038 / rules A2, A4, A7).
* No trajectory planner and no estimator: the reference arrives from the caller.
* It never writes to ``QuadState`` (``P4-B-5``).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from controllers.position.channels import (
    EPSILON_FORCE_N,
    CompositionConfig,
    VerticalChannel,
    VerticalChannelConfig,
    compose_force_vector,
    horizontal_limit_from_tilt,
)
from controllers.position.orientation import reference_attitude_quaternion
from controllers.reference import (
    AttitudeReference,
    ControlSaturationFlag,
    OuterLoopCommand,
    OuterLoopStatus,
    PositionReference,
)
from core.state import QuadState

__all__ = ["HorizontalChannelConfig", "PositionController"]


@dataclass(frozen=True, slots=True)
class HorizontalChannelConfig:
    """Injected gains and bound for the two horizontal channels (``control.position``).

    Frozen like every other injected value object, so a consumer cannot retune a running
    loop by mutating its configuration.
    """

    kp: float
    kd: float
    ratio_ki: float
    integral_limit_m_s: float

    def __post_init__(self) -> None:
        if self.kp <= 0.0:
            raise ValueError("kp must be > 0")
        if self.kd < 0.0:
            raise ValueError("kd must be >= 0")
        if self.ratio_ki < 0.0:
            raise ValueError("ratio_ki must be >= 0")
        if self.integral_limit_m_s <= 0.0:
            raise ValueError("integral_limit_m_s must be > 0")

    @property
    def ki(self) -> float:
        """Derived as ``ratio_ki * kp`` - see ``VerticalChannelConfig.ki`` for why."""
        return self.ratio_ki * self.kp


class PositionController:
    """3D loop: ``QuadState`` + ``PositionReference`` -> ``OuterLoopCommand``."""

    def __init__(
        self,
        *,
        vertical_config: VerticalChannelConfig,
        horizontal_config: HorizontalChannelConfig,
        composition: CompositionConfig,
        dt_s: float,
        max_thrust_N: float | None = None,
    ) -> None:
        if not np.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be positive and finite")
        if max_thrust_N is not None and max_thrust_N <= 0.0:
            raise ValueError("max_thrust_N must be > 0 when configured")
        self._vertical = VerticalChannel(vertical_config, gravity_mps2=composition.gravity_mps2)
        self._horizontal = horizontal_config
        self._composition = composition
        self._dt_s = float(dt_s)
        self._max_thrust_N = max_thrust_N
        self._xi_horizontal = np.zeros(3, dtype=float)
        self._gate_horizontal = 1.0
        self._step_count = 0
        self._flags: tuple[ControlSaturationFlag, ...] = ()
        self._last_status: OuterLoopStatus | None = None

    # ------------------------------------------------------------------ public
    def update(self, *, state: QuadState, reference: PositionReference) -> OuterLoopCommand:
        """One control cycle. Returns the thrust command and its attitude reference."""
        flags: list[ControlSaturationFlag] = []

        # --- vertical channel (shared with AltitudeController) -------------
        position_error_z = float(reference.position_ref_world_m[2]) - float(
            state.position_world_m[2]
        )
        velocity_ref = (
            np.zeros(3, dtype=float)
            if reference.velocity_ref_world_mps is None
            else np.asarray(reference.velocity_ref_world_mps, dtype=float)
        )
        acceleration_ref = (
            np.zeros(3, dtype=float)
            if reference.acceleration_ref_world_mps2 is None
            else np.asarray(reference.acceleration_ref_world_mps2, dtype=float)
        )
        velocity_error = velocity_ref - np.asarray(state.velocity_world_mps, dtype=float)

        vertical_step = self._vertical.update(
            position_error_m=position_error_z,
            velocity_error_mps=float(velocity_error[2]),
            acceleration_ref_mps2=float(acceleration_ref[2]),
            dt_s=self._dt_s,
        )
        if vertical_step.saturated:
            flags.append(ControlSaturationFlag.VERTICAL_ACCEL_LIMIT)
        if self._vertical.gate == 0.0:
            flags.append(ControlSaturationFlag.INTEGRAL_FROZEN_VERTICAL)
        if vertical_step.integral_projected:
            flags.append(ControlSaturationFlag.INTEGRAL_PROJECTED)

        # --- horizontal channels (x_w, y_w only; z belongs to the vertical) --
        position_error_xy = (
            np.asarray(reference.position_ref_world_m, dtype=float)[:2]
            - np.asarray(state.position_world_m, dtype=float)[:2]
        )
        raw_horizontal = (
            acceleration_ref[:2]
            + self._horizontal.kp * position_error_xy
            + self._horizontal.kd * velocity_error[:2]
            + self._horizontal.ki * self._xi_horizontal[:2]
        )

        # The tilt allowance needs the vertical force, which is why the vertical step is
        # computed first (P4-FV2's load-bearing order).
        vertical_force = self._composition.mass_kg * (
            vertical_step.acceleration_cmd_mps2 + self._composition.gravity_mps2
        )
        allowance = horizontal_limit_from_tilt(vertical_force, self._composition.theta_max_rad)
        magnitude = float(np.linalg.norm(raw_horizontal))
        horizontal_limited = magnitude > allowance > 0.0
        if horizontal_limited:
            horizontal_cmd = raw_horizontal * (allowance / magnitude)
            flags.append(ControlSaturationFlag.HORIZONTAL_ACCEL_LIMIT)
        else:
            horizontal_cmd = raw_horizontal

        # Conditional integration, per channel: horizontal saturation must not freeze the
        # vertical integral, because the two saturate for different physical reasons
        # (thrust capability vs tilt capability).
        self._gate_horizontal = 0.0 if horizontal_limited else 1.0
        if self._gate_horizontal > 0.0:
            candidate = self._xi_horizontal[:2] + self._dt_s * position_error_xy
            norm = float(np.linalg.norm(candidate))
            limit = self._horizontal.integral_limit_m_s
            if norm > limit > 0.0:
                # Magnitude projection, never per-component: a per-component clip would
                # rotate the integral (P4-IW4).
                self._xi_horizontal[:2] = candidate * (limit / norm)
                flags.append(ControlSaturationFlag.INTEGRAL_PROJECTED)
            else:
                self._xi_horizontal[:2] = candidate
        elif self._gate_horizontal == 0.0:
            flags.append(ControlSaturationFlag.INTEGRAL_FROZEN_HORIZONTAL)

        acceleration_cmd = np.array(
            [horizontal_cmd[0], horizontal_cmd[1], vertical_step.acceleration_cmd_mps2],
            dtype=float,
        )

        # --- composition (shared) ------------------------------------------
        composition = compose_force_vector(
            acceleration_cmd_world_mps2=acceleration_cmd,
            config=self._composition,
            horizontal_limit_N=allowance,
            max_thrust_N=self._max_thrust_N,
        )
        if composition.thrust_limited:
            flags.append(ControlSaturationFlag.THRUST_LIMIT)
        elif self._max_thrust_N is None:
            flags.append(ControlSaturationFlag.THRUST_BOUND_UNCONFIGURED)
        if composition.degenerate:
            flags.append(ControlSaturationFlag.THRUST_DIRECTION_DEGENERATE)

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
        force_norm = float(np.linalg.norm(composition.force_world_N))
        self._last_status = OuterLoopStatus(
            step_count=self._step_count,
            acceleration_cmd_world_mps2=acceleration_cmd,
            required_force_world_N=composition.force_world_N,
            thrust_direction_world=(
                composition.force_world_N / force_norm
                if force_norm > EPSILON_FORCE_N
                else np.array([0.0, 0.0, 1.0], dtype=float)
            ),
            total_thrust_N=composition.total_thrust_N,
            accumulation_gate_vertical=self._vertical.gate,
            accumulation_gate_horizontal=self._gate_horizontal,
            integral_vertical=self._vertical.integral,
            integral_horizontal=self._xi_horizontal,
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
        """Clear both integral states. Explicit only (RC-I5 discipline)."""
        self._vertical.reset()
        self._xi_horizontal = np.zeros(3, dtype=float)
        self._gate_horizontal = 1.0
        self._flags = ()

    @property
    def dt_s(self) -> float:
        """The control period this loop was constructed with (read-only)."""
        return self._dt_s

    @property
    def step_count(self) -> int:
        return self._step_count
