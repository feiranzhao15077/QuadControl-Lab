"""Minimal closed-loop verification harness (Phase 3B-3c).

WHAT THIS IS
------------
A verification *entry point*: the smallest thing that can actually close the loop

    attitude -> rate -> wrench -> allocate -> motor -> dynamics -> state -> ...

and produce evidence. It exists so the inner loops can be exercised against the real
mixer and the real rigid-body equation, instead of only against themselves.

It adds **no control law and no physics**. Everything it runs is already frozen
elsewhere and is called, not reimplemented:

* orchestration      : :class:`~controllers.pipeline.ControllerPipeline` (D-052)
* allocation         : :func:`core.mixer.allocate` (SA-3, D-021/D-024)
* thrust and torque  : :func:`core.motor.rotor_forces` (M-2/M-3)
* state equation     : :func:`core.dynamics.state_derivative` (D-12/C-19)

The **only** mathematics written here is the time advance: a fixed-step RK4 for the
13-dimensional state with the frozen quaternion renormalisation policy
(``simulation_params.yaml``: ``renormalise_quaternion: true``, S-2/M-06).

THE RK4 IS VERIFICATION-ONLY - RULED, NOT MERELY PREFERRED (D-054)
-----------------------------------------------------------------
This integrator **may not** be promoted into ``simulation/integrator``. Ruling
``P3B3C-O-1`` is closed with: *RK4 remains verification-only*. Phase 6 must implement
the real integrator independently, as a reusable pure step function aligned with every
contract of ``simulation_params.yaml``; lifting this loop instead would carry a
verification shortcut into the product. It makes no quadrotor assumption of its own -
it evaluates whatever the frozen state equation returns.

WHY ``experiments/`` (L5) AND NOT ``simulation/`` (L4)
-----------------------------------------------------
Architecture rule A5 lets ``experiments/`` depend on any layer; ``simulation/`` sits
*below* the control layer and must not reach into it. A closed loop needs the
controller, the mixer, the motor model and the dynamics at once, so L5 is the only
layer where it can live without inverting the call stack.

WHAT IT RECORDS
---------------
Every control cycle, not every physics step (the controller runs at
``control_rate_hz`` and the command is held constant across the physics substeps -
the zero-order hold of AC-24). Each record carries the allocator's own report, which
is what makes the D-028 / S-37 contract audible: a failure is **recorded and the run
continues** (NF-3), and nothing is repaired, clipped or hidden (NF-1/FB-1).

TIME
----
Simulation time is ``step_index * dt`` only; no clock is read anywhere
(``forbid_wall_clock``).
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from dataclasses import dataclass
from typing import TYPE_CHECKING, cast

import numpy as np

from controllers.pipeline import ControllerPipeline
from controllers.reference import AllocationFeedback, AttitudeReference
from core.dynamics import state_derivative
from core.mixer import (
    AllocationFailure,
    AllocationResult,
    Wrench,
    allocate,
    rotor_positions_body_m,
)
from core.motor import RotorForces, rotor_forces
from core.state import QuadState

if TYPE_CHECKING:  # pragma: no cover - typing only
    from core.params import QuadParams

__all__ = [
    "ClosedLoopLog",
    "ClosedLoopStep",
    "ClosedLoopVerification",
    "QuaternionHealth",
]

#: Number of state components (S-1). Read, never written to.
_STATE_DIMENSION = 13


@dataclass(frozen=True, slots=True)
class ClosedLoopStep:
    """One control cycle of closed-loop evidence.

    Field names mirror the contract they come from so a record can be read against
    the ruling without a translation table:

    * ``requested_wrench`` / ``achieved_wrench`` / ``alpha`` / ``failure_reason`` are
      the allocator's own report (``AllocationResult`` / ``AllocationFailure``);
    * ``allocation_ok`` and ``accumulation_gate`` are what the rate loop decided to do
      about it (RC-AW1/AW2);
    * ``saturated`` is the loop's own limit report (RC-I4), never a control branch.
    """

    time_s: float
    state: np.ndarray
    omega_body_radps: np.ndarray
    attitude_error_norm: float
    quaternion_norm_error: float
    commanded_wrench: Wrench
    allocation_ok: bool
    alpha: float
    achieved_wrench: Wrench | None
    failure_reason: str | None
    accumulation_gate: float
    torque_Nm: np.ndarray
    integral_body_rad: np.ndarray
    saturated: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class QuaternionHealth:
    """The numerical-quality evidence of M-06 / S-41.

    ``max_norm_error_before_renormalisation`` is the drift the integrator actually
    produced; it must stay under the configured warn threshold, because the threshold
    exists to make exactly this quantity observable rather than assumed.
    """

    max_norm_error_before_renormalisation: float
    max_norm_error_after_renormalisation: float
    steps: int


class ClosedLoopLog:
    """Immutable record of a run, with the accessors a verification needs."""

    def __init__(self, steps: tuple[ClosedLoopStep, ...], health: QuaternionHealth) -> None:
        self._steps = steps
        self._health = health

    def __len__(self) -> int:
        return len(self._steps)

    def __iter__(self) -> Iterator[ClosedLoopStep]:
        return iter(self._steps)

    @property
    def steps(self) -> tuple[ClosedLoopStep, ...]:
        return self._steps

    @property
    def health(self) -> QuaternionHealth:
        return self._health

    @property
    def failures(self) -> tuple[ClosedLoopStep, ...]:
        """Every cycle whose allocation failed - recorded, never acted upon (NF-1)."""
        return tuple(step for step in self._steps if not step.allocation_ok)

    @property
    def final(self) -> ClosedLoopStep:
        return self._steps[-1]

    def to_rows(self) -> list[dict[str, object]]:
        """Flat rows for logging or CSV. Scalars only, so a row is cheap to write.

        **Accepted as the Phase 6 logging baseline, not as a frozen final schema**
        (ruling ``P3B3C-O-3``): the field set may still grow or be renamed when the
        experiment layer lands, and any such change goes through an ADR. What is
        already fixed is the *contract* it serves - D-028 requires ``timestamp`` /
        ``requested_wrench`` / ``raw allocation`` / ``failure_reason``, and three of
        those four are here. ``timestamp`` is simulated time by design: there is no wall
        clock anywhere in the platform.
        """
        rows: list[dict[str, object]] = []
        for step in self._steps:
            achieved = step.achieved_wrench
            rows.append(
                {
                    "time_s": step.time_s,
                    "q_w": float(step.state[6]),
                    "q_x": float(step.state[7]),
                    "q_y": float(step.state[8]),
                    "q_z": float(step.state[9]),
                    "omega_x": float(step.omega_body_radps[0]),
                    "omega_y": float(step.omega_body_radps[1]),
                    "omega_z": float(step.omega_body_radps[2]),
                    "attitude_error_norm": step.attitude_error_norm,
                    "quaternion_norm_error": step.quaternion_norm_error,
                    "requested_thrust_N": step.commanded_wrench.total_thrust_N,
                    "requested_torque_x": float(step.commanded_wrench.torque_body_Nm[0]),
                    "requested_torque_y": float(step.commanded_wrench.torque_body_Nm[1]),
                    "requested_torque_z": float(step.commanded_wrench.torque_body_Nm[2]),
                    "allocation_ok": step.allocation_ok,
                    "alpha": step.alpha,
                    "achieved_torque_x": None if achieved is None else float(
                        achieved.torque_body_Nm[0]
                    ),
                    "failure_reason": step.failure_reason,
                    "accumulation_gate": step.accumulation_gate,
                    "integral_x": float(step.integral_body_rad[0]),
                    "saturated": ",".join(step.saturated),
                }
            )
        return rows


class ClosedLoopVerification:
    """Drives the frozen control chain against the frozen physics, and records it.

    CONSTRUCTION (injection only, D-038)
    ------------------------------------
    ``params`` is a fully loaded, validated parameter set; the harness reads the
    control groups, the inertia and the motor limits from it and passes each piece to
    the layer that owns it. Nothing is read from disk here.

    This class is the **only** place where a composed inertia tensor is built, and it
    is a verification entry point - i.e. the "caller/fixture" that D-038 names as
    owning that composition (open item ``P3B1-O-1``). The controllers still receive
    it by injection.
    """

    def __init__(
        self,
        *,
        params: QuadParams,
        dt_physics_s: float,
        dt_control_s: float,
    ) -> None:
        from core.dynamics import inertia_tensor_body_kgm2

        if dt_physics_s <= 0.0 or dt_control_s <= 0.0:
            raise ValueError("both time steps must be positive")
        # The loader types the two frozen control groups as optional because the *schema*
        # permits null there in general (CL-1); schema 2.3.0 made them required for the
        # baseline file, so a set without them cannot fly a closed loop. Fail loudly here
        # rather than letting a None reach the controller constructors.
        if params.control.attitude is None or params.control.rate is None:
            raise ValueError(
                "the parameter set has no rate/attitude control configuration; both groups are "
                "required to close the loop (schema 2.3.0 / D-045)"
            )
        substeps = dt_control_s / dt_physics_s
        if abs(substeps - round(substeps)) > 1e-9 or round(substeps) < 1:
            raise ValueError(
                f"control period ({dt_control_s}) must be an integer multiple of the physics "
                f"step ({dt_physics_s}) with at least one substep: {substeps!r}"
            )
        self._params = params
        self._attitude_config = params.control.attitude
        self._rate_config = params.control.rate
        self._dt_physics = float(dt_physics_s)
        self._dt_control = float(dt_control_s)
        self._substeps = round(substeps)
        self._inertia = inertia_tensor_body_kgm2(params)
        self._pipeline = self._build_pipeline()
        self._reset_health()

    # ---------------------------------------------------------------- wiring
    def _build_pipeline(self) -> ControllerPipeline:
        from controllers.attitude import AttitudeController
        from controllers.rate import RateController

        attitude = AttitudeController(config=self._attitude_config)
        rate = RateController(
            config=self._rate_config,
            inertia_kgm2=self._inertia,
            dt_control_s=self._dt_control,
        )
        return ControllerPipeline(attitude=attitude, rate=rate)

    def _reset_health(self) -> None:
        self._max_norm_error_before = 0.0
        self._max_norm_error_after = 0.0
        self._physics_steps = 0

    # ---------------------------------------------------------------- access
    @property
    def pipeline(self) -> ControllerPipeline:
        """The orchestration layer under test (D-052). Exposed read-only for evidence."""
        return self._pipeline

    @property
    def dt_control_s(self) -> float:
        return self._dt_control

    @property
    def substeps_per_control_s(self) -> int:
        """Physics substeps per control cycle - derived, never stored (D-035)."""
        return self._substeps

    # ------------------------------------------------------------------ run
    def run(
        self,
        *,
        initial_state: QuadState,
        reference: AttitudeReference | Callable[[float], AttitudeReference],
        duration_s: float,
    ) -> ClosedLoopLog:
        """Close the loop for ``duration_s`` and return the recorded evidence.

        ``reference`` is the attitude trajectory: a constant
        :class:`~controllers.reference.AttitudeReference` (a step/release case) or a
        callable ``t -> AttitudeReference`` for a time-varying one. Note that no
        reference *rate* is derived by differencing a trajectory here (RC-U10): a
        time-varying reference must state its own feedforward.
        """
        from controllers.reference import AttitudeReference

        self._reset_health()
        state = initial_state
        cycles = round(duration_s / self._dt_control)
        if cycles < 1:
            raise ValueError(f"duration_s={duration_s!r} is shorter than one control period")

        hover_thrust = self._params.body.mass_kg * self._params.environment.gravity_mps2
        feedback = None
        records: list[ClosedLoopStep] = []

        for cycle in range(cycles):
            current_reference = (
                reference
                if isinstance(reference, AttitudeReference)
                else reference(cycle * self._dt_control)
            )

            step = self._pipeline.step(
                state=state,
                reference=current_reference,
                total_thrust_N=hover_thrust,
                dt_control_s=self._dt_control,
                feedback=feedback,
            )

            # --- allocation (core/mixer, unmodified) ------------------------
            outcome = allocate(requested_wrench=step.wrench, params=self._params)
            feedback = self._feedback_from(outcome, step.step_index)

            # --- actuator layer (core/motor, unmodified) --------------------
            if isinstance(outcome, AllocationResult):
                forces = rotor_forces(outcome.rotor_speed_squared_radps2, self._params)
                torque = self._torque_from_rotor_forces(forces)
            else:
                # A failure means no rotor command exists (AS-4). The physically honest
                # response in a verification harness is "no actuator torque was
                # available", which is a *recorded* event, not a repaired request.
                torque = np.zeros(3)

            # --- physics (core/dynamics, unmodified), zero-order hold -------
            state = self._advance(
                state=state,
                total_thrust_N=hover_thrust,
                torque_body_Nm=torque,
            )

            status = self._pipeline._rate.status()
            records.append(
                ClosedLoopStep(
                    time_s=(cycle + 1) * self._dt_control,
                    state=state.as_vector().copy(),
                    omega_body_radps=np.array(state.angular_velocity_body_radps, copy=True),
                    attitude_error_norm=self._attitude_error_norm(state, current_reference),
                    quaternion_norm_error=state.quaternion_norm_error,
                    commanded_wrench=step.wrench,
                    allocation_ok=feedback.allocation_ok,
                    alpha=feedback.alpha,
                    achieved_wrench=cast("Wrench | None", feedback.achieved_wrench),
                    failure_reason=feedback.failure_reason,
                    accumulation_gate=status.accumulation_gate,
                    torque_Nm=np.array(torque, copy=True),
                    integral_body_rad=np.array(status.integral_body_rad, copy=True),
                    saturated=tuple(str(flag) for flag in status.saturated),
                )
            )

        health = QuaternionHealth(
            max_norm_error_before_renormalisation=self._max_norm_error_before,
            max_norm_error_after_renormalisation=self._max_norm_error_after,
            steps=self._physics_steps,
        )
        return ClosedLoopLog(tuple(records), health)

    # ------------------------------------------------------------ internals
    def _torque_from_rotor_forces(self, forces: RotorForces) -> np.ndarray:
        """Compose the body torque the rotors actually produce (D-16a/b/c, D-17).

        ``core.motor`` reports the per-rotor thrust and the signed yaw reaction, not a
        composite torque (its dataclass says so), so the moment arm is applied here -
        the same closed form the frozen dynamics use:

            tau = sum_i r_i x (T_i z_b) + sum_i tau_z,i      with r_i = [x_i, y_i, 0]

        which reduces to ``tau_x = sum y_i T_i``, ``tau_y = -sum x_i T_i``,
        ``tau_z = sum tau_z,i``. This is the *achieved* actuator torque, deliberately
        computed from the delivered forces rather than read back from the allocator's
        ``achieved_wrench``: if the two ever disagreed, that disagreement is exactly
        what a closed-loop verification should expose.
        """
        positions = rotor_positions_body_m(self._params)
        thrust = np.asarray(forces.thrust_N, dtype=float)
        torque_x = float(np.sum(positions[:, 1] * thrust))
        torque_y = float(-np.sum(positions[:, 0] * thrust))
        torque_z = float(forces.total_yaw_torque_body_Nm)
        return np.array([torque_x, torque_y, torque_z], dtype=float)

    @staticmethod
    def _feedback_from(
        outcome: AllocationResult | AllocationFailure, step_index: int
    ) -> AllocationFeedback:
        return AllocationFeedback.from_result(outcome, step_index=step_index)

    def _attitude_error_norm(self, state: QuadState, reference: AttitudeReference) -> float:
        """``|e_att|`` in the frozen ``2 sin(theta/2)`` convention (AT-E3)."""
        from controllers.attitude import attitude_error_body_rad

        error, _ = attitude_error_body_rad(state.attitude_wb, reference.q_ref_wb)
        return float(np.linalg.norm(error))

    def _derivative(
        self, state: QuadState, total_thrust_N: float, torque_body_Nm: np.ndarray
    ) -> np.ndarray:
        """The frozen state equation, in the frozen component order (D-17)."""
        return state_derivative(
            state=state,
            params=self._params,
            total_thrust_N=total_thrust_N,
            torque_body_Nm=torque_body_Nm,
        ).as_vector()

    def _advance(
        self, *, state: QuadState, total_thrust_N: float, torque_body_Nm: np.ndarray
    ) -> QuadState:
        """One control period by fixed-step RK4 with the frozen renormalisation policy.

        This is the only mathematics this module owns. It is a plain RK4 on
        ``xdot = f(x)`` with the command held constant across the substeps (AC-24) and
        ``q <- q/|q|`` after every substep (S-2, ``renormalise_quaternion: true``).
        The drift *before* renormalisation is accumulated into the health record,
        because M-06 exists precisely to make that quantity observable.
        """
        vector = state.as_vector().copy()
        dt = self._dt_physics
        for _ in range(self._substeps):
            k1 = self._derivative(QuadState.from_vector(vector), total_thrust_N, torque_body_Nm)
            k2 = self._derivative(
                QuadState.from_vector(vector + 0.5 * dt * k1), total_thrust_N, torque_body_Nm
            )
            k3 = self._derivative(
                QuadState.from_vector(vector + 0.5 * dt * k2), total_thrust_N, torque_body_Nm
            )
            k4 = self._derivative(
                QuadState.from_vector(vector + dt * k3), total_thrust_N, torque_body_Nm
            )
            vector = vector + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)

            norm = float(np.linalg.norm(vector[6:10]))
            self._max_norm_error_before = max(self._max_norm_error_before, abs(norm - 1.0))
            vector[6:10] = vector[6:10] / norm
            self._max_norm_error_after = max(
                self._max_norm_error_after, abs(float(np.linalg.norm(vector[6:10])) - 1.0)
            )
            self._physics_steps += 1
        return QuadState.from_vector(vector)
