"""Outer-loop closed-loop verification harness (Phase 4-6).

WHAT THIS IS
------------
The Phase 3B-3c harness (:class:`~experiments.closed_loop_verification.ClosedLoopVerification`)
closed the *inner* loop and drove it with a constant hover thrust. This module closes the
**whole** chain instead:

    OuterLoopController -> ControllerPipeline -> RateController -> allocate
                        -> motor -> dynamics -> state -> ...

and lets the outer loop actually own the thrust, which is the one thing Phase 3B could not
exercise because no outer loop existed.

It adds **no control law and no physics**. Everything is called, not reimplemented:

* outer loop      : ``AltitudeController`` / ``PositionController`` (Phase 4-5)
* inner chain     : ``ControllerPipeline`` (D-052), unmodified
* allocation      : ``core.mixer.allocate`` (SA-3, D-021/D-024)
* thrust / torque : ``core.motor.rotor_forces`` (M-2/M-3)
* state equation  : ``core.dynamics.state_derivative`` (D-12/C-19)
* time advance    : **reused** from :class:`ClosedLoopVerification` (its verification-only
  RK4, D-053/D-054). It is neither copied nor modified.

WHY THE INNER HARNESS IS COMPOSED RATHER THAN EXTENDED
------------------------------------------------------
``ClosedLoopVerification`` is a delivered, ruled artifact: D-054 fixes its RK4 as
verification-only and its log as the Phase 6 baseline. Adding outer-loop fields to it would
change a frozen contract, so the outer loop is a **separate** harness that holds an inner
one and delegates the integrator to it. The inner public entry point (``run``) always
drives hover thrust, which is precisely the assumption the outer loop removes, so this
harness drives the composed pipeline itself; the helpers it calls back into are the
integrator and the rotor-torque composition, both pure in effect.

RATES
-----
Outer loop at ``dt_outer_s``, inner pipeline at ``dt_control_s``, integrator at
``dt_physics_s``. The inner period must be an integer multiple of the physics step and the
outer period an integer multiple of the inner one; both are checked rather than assumed,
because a non-integer ratio silently changes which cycle acts on stale data (P4-S-3).

WHAT IT DELIBERATELY DOES NOT DO
--------------------------------
* It never routes ``AllocationFeedback`` into the outer loop: the report goes to the inner
  pipeline only, as D-034/AT-36 require.
* It never repairs, clips or hides an allocation failure (NF-1/FB-4). A failure is
  recorded and the run continues with zero actuator torque, the physically honest
  consequence of having no rotor command (AS-4).
* It defines no metric beyond what a test needs in order to state a fact.

SCOPE OF THE EVIDENCE - READ BEFORE CITING ANY RESULT
-----------------------------------------------------
Passing these scenarios shows the chain is **self-consistent and behaves as designed on
the enumerated cases**. It is **not** a stability proof:

* no Lyapunov function is constructed and no region of attraction is claimed;
* the gains are the frozen baseline choices; nothing here is tuned for performance;
* the integrator is the verification-only RK4, and ``P3B3C-O-1``/D-054 forbid promoting it
  into ``simulation/integrator``;
* the plant is the frozen baseline (quasi-static motors, no aerodynamic drag, no sensor
  noise), so no result here speaks to a real aircraft.

TIME
----
Simulation time only: ``t = outer_cycle * dt_outer_s``. No clock is read anywhere
(``forbid_wall_clock``).
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from controllers.position import (
    AltitudeController,
    CompositionConfig,
    HorizontalChannelConfig,
    PositionController,
    VerticalChannelConfig,
)
from controllers.reference import (
    AltitudeReference,
    OuterLoopCommand,
    OuterLoopStatus,
    PositionReference,
)
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import AllocationResult, Wrench, allocate
from core.motor import rotor_forces
from core.state import QuadState
from experiments.closed_loop_verification import ClosedLoopVerification, QuaternionHealth

if TYPE_CHECKING:  # pragma: no cover - typing only
    from core.params import QuadParams

__all__ = [
    "OuterLoopLog",
    "OuterLoopStep",
    "OuterLoopVerification",
]

_VECTOR_SIZE = 3


@dataclass(frozen=True, slots=True)
class OuterLoopStep:
    """One **outer** cycle: what the outer loop asked for and what physics did with it.

    Records the command *and* the achieved quantities, because the interesting failures in
    a cascade live in the gap between them: a thrust that was requested but clipped, a
    tilt that was asked for but not realised, a horizontal acceleration that was commanded
    while the vehicle moved the other way.
    """

    time_s: float
    outer_cycle: int
    inner_cycles: int
    state: np.ndarray
    #: Reference the outer loop was tracking this cycle (World ENU), for error series.
    reference_position_world_m: np.ndarray
    total_thrust_N: float
    required_force_world_N: np.ndarray
    thrust_direction_world: np.ndarray
    tilt_rad: float
    horizontal_accel_cmd_mps2: np.ndarray
    saturated: tuple[str, ...]
    integral_vertical_m_s: float
    integral_horizontal_m_s: np.ndarray
    accumulation_gate_vertical: float
    yaw_ref_rad: float
    #: Inner-chain facts for the identity checks.
    commanded_wrench: Wrench
    allocation_ok: bool
    alpha: float
    achieved_wrench: Wrench | None
    failure_reason: str | None
    rotor_torque_Nm: np.ndarray

    def __post_init__(self) -> None:
        for name in (
            "state",
            "reference_position_world_m",
            "required_force_world_N",
            "thrust_direction_world",
            "horizontal_accel_cmd_mps2",
            "integral_horizontal_m_s",
            "rotor_torque_Nm",
        ):
            frozen = np.array(np.asarray(getattr(self, name), dtype=float), dtype=float, copy=True)
            frozen.setflags(write=False)
            object.__setattr__(self, name, frozen)

    @property
    def position_world_m(self) -> np.ndarray:
        return np.asarray(self.state[:3], dtype=float)

    @property
    def velocity_world_mps(self) -> np.ndarray:
        return np.asarray(self.state[3:6], dtype=float)

    @property
    def altitude_error_m(self) -> float:
        """``z - z_ref`` this cycle (positive means the vehicle is above the reference)."""
        return float(self.position_world_m[2] - self.reference_position_world_m[2])

    @property
    def position_error_m(self) -> np.ndarray:
        return self.position_world_m - self.reference_position_world_m

    @property
    def horizontal_error_m(self) -> float:
        return float(np.linalg.norm(self.position_error_m[:2]))


@dataclass(frozen=True, slots=True)
class OuterLoopLog:
    """The recorded evidence of one outer-loop run."""

    steps: tuple[OuterLoopStep, ...]
    health: QuaternionHealth

    def __len__(self) -> int:
        return len(self.steps)

    def __iter__(self) -> Iterator[OuterLoopStep]:
        return iter(self.steps)

    @property
    def final(self) -> OuterLoopStep:
        if not self.steps:
            raise ValueError("the log is empty")
        return self.steps[-1]

    @property
    def failures(self) -> tuple[OuterLoopStep, ...]:
        """Cycles the allocator could not realise - recorded, never repaired."""
        return tuple(step for step in self.steps if not step.allocation_ok)

    def altitude_error_series(self) -> np.ndarray:
        return np.array([step.altitude_error_m for step in self.steps], dtype=float)

    def horizontal_error_series(self) -> np.ndarray:
        return np.array([step.horizontal_error_m for step in self.steps], dtype=float)

    def tilt_series(self) -> np.ndarray:
        return np.array([step.tilt_rad for step in self.steps], dtype=float)

    def thrust_series(self) -> np.ndarray:
        return np.array([step.total_thrust_N for step in self.steps], dtype=float)

    def any_flagged(self, flag: str) -> bool:
        return any(flag in step.saturated for step in self.steps)

    def to_rows(self) -> tuple[dict[str, float | int | bool | str], ...]:
        """Flatten to scalar rows (a Phase 6 logging baseline, not a frozen schema)."""
        rows: list[dict[str, float | int | bool | str]] = []
        for step in self.steps:
            rows.append(
                {
                    "time_s": step.time_s,
                    "outer_cycle": step.outer_cycle,
                    "inner_cycles": step.inner_cycles,
                    "total_thrust_N": step.total_thrust_N,
                    "tilt_rad": step.tilt_rad,
                    "altitude_error_m": step.altitude_error_m,
                    "horizontal_error_m": step.horizontal_error_m,
                    "horizontal_accel_cmd_x": float(step.horizontal_accel_cmd_mps2[0]),
                    "horizontal_accel_cmd_y": float(step.horizontal_accel_cmd_mps2[1]),
                    "allocation_ok": step.allocation_ok,
                    "alpha": step.alpha,
                    "yaw_ref_rad": step.yaw_ref_rad,
                    "integral_vertical_m_s": step.integral_vertical_m_s,
                    "achieved_thrust_N": (
                        step.achieved_wrench.total_thrust_N if step.achieved_wrench else 0.0
                    ),
                    "flags": ",".join(step.saturated),
                }
            )
        return tuple(rows)


class OuterLoopVerification:
    """Closes the full outer+inner chain and records it.

    Injection only (D-038): the parameter set arrives validated, and the inertia tensor is
    composed here because this harness is the caller/fixture D-038 names as owning that
    composition (``P3B1-O-1``, still deferred by D-054).
    """

    def __init__(
        self,
        *,
        params: QuadParams,
        dt_physics_s: float,
        dt_control_s: float,
        dt_outer_s: float,
        max_thrust_N: float | None = None,
    ) -> None:
        if params.control.altitude is None or params.control.position is None:
            raise ValueError(
                "the parameter set has no outer-loop configuration; control.altitude and "
                "control.position are required to close the outer loop (D-060)"
            )
        if dt_outer_s <= 0.0:
            raise ValueError("dt_outer_s must be positive")

        # The inner harness owns the pipeline and the verification-only integrator.
        # Composed rather than subclassed so the pipeline is constructed in one place.
        self._inner = ClosedLoopVerification(
            params=params, dt_physics_s=dt_physics_s, dt_control_s=dt_control_s
        )
        inner_per_outer = dt_outer_s / dt_control_s
        if abs(inner_per_outer - round(inner_per_outer)) > 1e-9 or round(inner_per_outer) < 1:
            raise ValueError(
                f"the outer period ({dt_outer_s}) must be an integer multiple of the control "
                f"period ({dt_control_s}); got {inner_per_outer!r}. A non-integer ratio would "
                f"silently change which cycle acts on stale data (P4-S-3)"
            )

        self._params = params
        self._dt_outer = float(dt_outer_s)
        self._dt_control = float(dt_control_s)
        self._inner_per_outer = round(inner_per_outer)
        # The amplitude bound the outer loop consumes. It defaults to the configured value
        # (D-049 puts it in control.limits) but is overridable so a scenario can actually
        # reach the saturated regime: with the baseline bound and the baseline tilt limit,
        # the reachable thrust stays below it and the thrust-limit path would otherwise be
        # untestable. Overriding here does not change any gain or the control law.
        self._max_thrust_N = (
            params.control.limits.max_thrust_N if max_thrust_N is None else float(max_thrust_N)
        )
        if self._max_thrust_N is not None and self._max_thrust_N <= 0.0:
            raise ValueError("max_thrust_N must be > 0 when given")

        altitude = params.control.altitude
        position = params.control.position
        attitude = params.control.attitude
        assert altitude is not None and position is not None and attitude is not None
        self._composition = CompositionConfig(
            mass_kg=params.body.mass_kg,
            gravity_mps2=params.environment.gravity_mps2,
            theta_max_rad=attitude.max_tilt_rad,
        )
        self._vertical_config = VerticalChannelConfig(
            kp=altitude.kp_altitude,
            kd=altitude.kd_altitude,
            ratio_ki=altitude.ratio_ki_altitude,
            a_max_up_mps2=altitude.a_max_up_mps2,
            ratio_max_down=altitude.ratio_max_down_altitude,
            integral_limit_m_s=altitude.integral_limit_altitude_m,
        )
        self._horizontal_config = HorizontalChannelConfig(
            kp=position.kp_position,
            kd=position.kd_position,
            ratio_ki=position.ratio_ki_position,
            integral_limit_m_s=position.integral_limit_position_m,
        )
        self._inertia = inertia_tensor_body_kgm2(params)

    # ------------------------------------------------------------------ access
    @property
    def inner(self) -> ClosedLoopVerification:
        """The composed inner harness (pipeline and integrator reused as-is)."""
        return self._inner

    @property
    def dt_outer_s(self) -> float:
        return self._dt_outer

    @property
    def dt_control_s(self) -> float:
        return self._dt_control

    @property
    def control_cycles_per_outer(self) -> int:
        """Inner cycles per outer cycle - derived from the two periods, never stored."""
        return self._inner_per_outer

    @property
    def inertia_kgm2(self) -> np.ndarray:
        return self._inertia

    def build_altitude_controller(self) -> AltitudeController:
        return AltitudeController(
            config=self._vertical_config,
            composition=self._composition,
            dt_s=self._dt_outer,
            max_thrust_N=self._max_thrust_N,
        )

    def build_position_controller(self) -> PositionController:
        return PositionController(
            vertical_config=self._vertical_config,
            horizontal_config=self._horizontal_config,
            composition=self._composition,
            dt_s=self._dt_outer,
            max_thrust_N=self._max_thrust_N,
        )

    # ------------------------------------------------------------------ run
    def run_altitude(
        self,
        *,
        initial_state: QuadState,
        reference: AltitudeReference | Callable[[float], AltitudeReference],
        duration_s: float,
    ) -> OuterLoopLog:
        """Close the loop with ``AltitudeController`` owning the thrust channel."""
        controller = self.build_altitude_controller()

        def evaluate(
            state: QuadState, time_s: float
        ) -> tuple[OuterLoopCommand, OuterLoopStatus, np.ndarray, float]:
            current = reference if isinstance(reference, AltitudeReference) else reference(time_s)
            command = controller.update(state=state, reference=current)
            target = np.array([0.0, 0.0, float(current.altitude_ref_m)], dtype=float)
            return command, controller.status(), target, float(current.yaw_ref_rad)

        return self._run(initial_state=initial_state, duration_s=duration_s, evaluate=evaluate)

    def run_position(
        self,
        *,
        initial_state: QuadState,
        reference: PositionReference | Callable[[float], PositionReference],
        duration_s: float,
    ) -> OuterLoopLog:
        """Close the loop with ``PositionController`` owning thrust and attitude reference."""
        controller = self.build_position_controller()

        def evaluate(
            state: QuadState, time_s: float
        ) -> tuple[OuterLoopCommand, OuterLoopStatus, np.ndarray, float]:
            current = reference if isinstance(reference, PositionReference) else reference(time_s)
            command = controller.update(state=state, reference=current)
            target = np.array(current.position_ref_world_m, dtype=float)
            return command, controller.status(), target, float(current.yaw_ref_rad)

        return self._run(initial_state=initial_state, duration_s=duration_s, evaluate=evaluate)

    # ------------------------------------------------------------ internals
    def _run(
        self,
        *,
        initial_state: QuadState,
        duration_s: float,
        evaluate: Callable[
            [QuadState, float], tuple[OuterLoopCommand, OuterLoopStatus, np.ndarray, float]
        ],
    ) -> OuterLoopLog:
        outer_cycles = round(duration_s / self._dt_outer)
        if outer_cycles < 1:
            raise ValueError(f"duration_s={duration_s!r} is shorter than one outer period")

        pipeline = self._inner.pipeline
        state = initial_state
        feedback = None
        records: list[OuterLoopStep] = []
        inner_cycles = 0

        for cycle in range(outer_cycles):
            time_s = cycle * self._dt_outer
            command, status, target, yaw_ref = evaluate(state, time_s)

            # The pair (AttitudeReference, total_thrust_N) is replaced together and then
            # HELD across the inner cycles, never updated one half at a time (P4-S-3).
            torque = np.zeros(_VECTOR_SIZE)
            achieved: Wrench | None = None
            allocation_ok = True
            alpha = 1.0
            failure_reason: str | None = None
            requested: Wrench | None = None

            for _ in range(self._inner_per_outer):
                step = pipeline.step(
                    state=state,
                    reference=command.attitude_reference,
                    total_thrust_N=command.total_thrust_N,
                    dt_control_s=self._dt_control,
                    feedback=feedback,
                )
                requested = step.wrench

                outcome = allocate(requested_wrench=step.wrench, params=self._params)
                feedback = self._inner._feedback_from(outcome, step.step_index)
                allocation_ok = feedback.allocation_ok
                alpha = feedback.alpha
                achieved = (
                    feedback.achieved_wrench
                    if isinstance(feedback.achieved_wrench, Wrench)
                    else None
                )
                failure_reason = feedback.failure_reason

                if isinstance(outcome, AllocationResult):
                    forces = rotor_forces(outcome.rotor_speed_squared_radps2, self._params)
                    torque = self._inner._torque_from_rotor_forces(forces)
                else:
                    # No rotor command exists (AS-4), so no actuator torque is available.
                    # Recorded, never repaired (NF-1/FB-4).
                    torque = np.zeros(_VECTOR_SIZE)

                state = self._inner._advance(
                    state=state,
                    total_thrust_N=command.total_thrust_N,
                    torque_body_Nm=torque,
                )
                inner_cycles += 1

            assert requested is not None  # at least one inner cycle ran
            records.append(
                OuterLoopStep(
                    time_s=time_s,
                    outer_cycle=cycle,
                    inner_cycles=inner_cycles,
                    state=state.as_vector().copy(),
                    reference_position_world_m=target,
                    total_thrust_N=float(command.total_thrust_N),
                    required_force_world_N=status.required_force_world_N,
                    thrust_direction_world=status.thrust_direction_world,
                    tilt_rad=self._tilt_of(status.thrust_direction_world),
                    horizontal_accel_cmd_mps2=np.asarray(
                        status.acceleration_cmd_world_mps2, dtype=float
                    )[:2],
                    saturated=tuple(str(flag.value) for flag in status.saturated),
                    integral_vertical_m_s=float(status.integral_vertical),
                    integral_horizontal_m_s=status.integral_horizontal,
                    accumulation_gate_vertical=float(status.accumulation_gate_vertical),
                    yaw_ref_rad=yaw_ref,
                    commanded_wrench=requested,
                    allocation_ok=allocation_ok,
                    alpha=alpha,
                    achieved_wrench=achieved,
                    failure_reason=failure_reason,
                    rotor_torque_Nm=torque,
                )
            )

        health = QuaternionHealth(
            max_norm_error_before_renormalisation=self._inner._max_norm_error_before,
            max_norm_error_after_renormalisation=self._inner._max_norm_error_after,
            steps=self._inner._physics_steps,
        )
        return OuterLoopLog(tuple(records), health)

    @staticmethod
    def _tilt_of(thrust_direction_world: np.ndarray) -> float:
        direction = np.asarray(thrust_direction_world, dtype=float)
        return float(np.arccos(np.clip(direction[2], -1.0, 1.0)))
