"""Minimal IDEAL_BENCHMARK versus ESTIMATED attitude-inner-loop experiment.

The experiment intentionally holds the supplied truth state fixed.  It validates the
observation-to-controller assembly and records the already-owned allocation, actuator,
and rotor-state outcomes; it is not a flight simulation and does not make a closed-loop
performance claim.
"""

from __future__ import annotations

from dataclasses import dataclass
from itertools import pairwise
from math import isfinite

import numpy as np

from controllers import ControllerPipeline
from controllers.attitude import AttitudeController
from controllers.rate import RateController
from controllers.reference import AllocationFeedback, AttitudeReference
from core.contracts import (
    ActuatorDecisionContext,
    ActuatorDecisionStatus,
    ObservationSource,
    ObservationValidity,
    V1ActuatorPolicy,
)
from core.dynamics import inertia_tensor_body_kgm2
from core.mixer import AllocationFailure, AllocationResult, allocate
from core.params import QuadParams
from core.state import quaternion_from_euler_zyx, stationary_state
from experiments.simulation.metrics import quaternion_geodesic_error_rad
from experiments.simulation.observation_inner_loop import (
    AttitudeInnerLoopObservationPath,
)
from simulation.motors import FirstOrderRotorModel, RotorCommand, RotorDynamicsSpec, RotorState

__all__ = [
    "InnerLoopHoldExperimentResult",
    "InnerLoopHoldSample",
    "run_attitude_inner_loop_hold",
]


@dataclass(frozen=True, slots=True)
class InnerLoopHoldSample:
    """One full-rate sample from the fixed-state inner-loop experiment."""

    step_index: int
    timestamp_s: float
    observation_source: ObservationSource
    observation_validity: bool
    field_validity: ObservationValidity
    attitude_error_rad: float
    body_rate_norm_radps: float
    allocation_status: str
    allocation_failure_reason: str | None
    actuator_status: ActuatorDecisionStatus
    rotor_command_squared_radps2: tuple[float, ...] | None
    rotor_state_radps: tuple[float, ...] | None
    motor_state_limited: bool


@dataclass(frozen=True, slots=True)
class InnerLoopHoldExperimentResult:
    """In-memory result for one explicit observation source."""

    source: ObservationSource
    seed: int
    dt_control_s: float
    state_was_integrated: bool
    samples: tuple[InnerLoopHoldSample, ...]
    metrics: dict[str, float | int | bool | str | None]


def run_attitude_inner_loop_hold(
    *,
    params: QuadParams,
    source: ObservationSource,
    seed: int = 0,
    steps: int = 10,
    dt_control_s: float = 0.01,
) -> InnerLoopHoldExperimentResult:
    """Compare one fixed-state attitude-hold path for an explicit source.

    ``state_was_integrated`` is always ``False`` by design.  The experiment is a
    regression of the observation/controller assembly, not evidence about plant
    stability, robustness, or real-aircraft behaviour.
    """
    if source not in (ObservationSource.IDEAL_BENCHMARK, ObservationSource.ESTIMATED):
        raise ValueError("source must be IDEAL_BENCHMARK or ESTIMATED")
    if type(seed) is not int:
        raise TypeError("seed must be an int")
    if type(steps) is not int or steps <= 0:
        raise ValueError("steps must be a positive int")
    if isinstance(dt_control_s, bool) or not isfinite(dt_control_s) or dt_control_s <= 0.0:
        raise ValueError("dt_control_s must be finite and positive")
    if params.control.attitude is None or params.control.rate is None:
        raise ValueError("inner-loop experiment requires attitude and rate parameters")

    reference = AttitudeReference(q_ref_wb=quaternion_from_euler_zyx(0.0, 0.0, 0.0))
    controller = ControllerPipeline(
        attitude=AttitudeController(config=params.control.attitude),
        rate=RateController(
            config=params.control.rate,
            inertia_kgm2=inertia_tensor_body_kgm2(params),
            dt_control_s=float(dt_control_s),
        ),
    )
    path = AttitudeInnerLoopObservationPath(
        source=source,
        controller=controller,
        attitude_reference=reference,
        collective_thrust_N=params.body.mass_kg * params.environment.gravity_mps2,
        dt_control_s=float(dt_control_s),
        random_seed=seed,
    )

    rotor_model = FirstOrderRotorModel(spec=RotorDynamicsSpec(tau_m_s=0.0))
    rotor_state = RotorState.at_rest(rotor_count=params.frame.rotor_count)
    policy = V1ActuatorPolicy(
        command_factory=lambda values: RotorCommand(
            rotor_speed_squared_radps2=values
        )
    )
    truth = stationary_state(altitude_m=1.0)
    feedback: AllocationFeedback | None = None
    samples: list[InnerLoopHoldSample] = []

    for step_index in range(steps):
        timestamp_s = float(step_index) * float(dt_control_s)
        trace = path.step(state=truth, time_s=timestamp_s, feedback=feedback)
        outcome = allocate(requested_wrench=trace.control_step.wrench, params=params)
        decision = policy.decide(
            allocation_outcome=outcome,
            previous_actuator_state=rotor_state,
            context=ActuatorDecisionContext(
                step_index=step_index,
                time_s=timestamp_s,
            ),
        )

        motor_limited = False
        command_values: tuple[float, ...] | None = None
        state_values: tuple[float, ...] | None = None
        if decision.command is not None:
            rotor_step = rotor_model.step(
                command=decision.command,
                state=rotor_state,
                params=params,
                dt_s=float(dt_control_s),
            )
            rotor_state = rotor_step.state
            motor_limited = rotor_step.saturation.was_limited
            command_values = tuple(
                float(value) for value in decision.command.rotor_speed_squared_radps2
            )
            state_values = tuple(float(value) for value in rotor_state.rotor_speed_radps)

        if isinstance(outcome, AllocationResult):
            allocation_status = outcome.status
            failure_reason = None
        elif isinstance(outcome, AllocationFailure):
            allocation_status = "failure"
            failure_reason = outcome.failure_reason.value
        else:  # pragma: no cover - allocator union guard
            raise TypeError("allocator returned an unknown outcome")

        field_validity = trace.observation.field_validity
        assert field_validity is not None
        samples.append(
            InnerLoopHoldSample(
                step_index=step_index,
                timestamp_s=trace.observation.timestamp,
                observation_source=trace.observation.source,
                observation_validity=trace.observation.validity,
                field_validity=field_validity,
                attitude_error_rad=quaternion_geodesic_error_rad(
                    reference.q_ref_wb,
                    trace.observation.state.attitude_wb,
                ),
                body_rate_norm_radps=float(
                    np.linalg.norm(trace.observation.state.angular_velocity_body_radps)
                ),
                allocation_status=allocation_status,
                allocation_failure_reason=failure_reason,
                actuator_status=decision.status,
                rotor_command_squared_radps2=command_values,
                rotor_state_radps=state_values,
                motor_state_limited=motor_limited,
            )
        )
        feedback = AllocationFeedback.from_result(outcome, step_index=step_index)

    allocation_failure_count = sum(
        sample.allocation_status == "failure" for sample in samples
    )
    motor_limiting_count = sum(sample.motor_state_limited for sample in samples)
    attitude_errors = np.array(
        [sample.attitude_error_rad for sample in samples],
        dtype=float,
    )
    body_rates = np.array(
        [sample.body_rate_norm_radps for sample in samples],
        dtype=float,
    )
    metrics: dict[str, float | int | bool | str | None] = {
        "observation_source": source.value,
        "sample_count": len(samples),
        "final_attitude_error_rad": float(attitude_errors[-1]),
        "max_attitude_error_rad": float(np.max(attitude_errors)),
        "max_body_rate_norm_radps": float(np.max(body_rates)),
        "allocation_failure_count": allocation_failure_count,
        "motor_state_limiting_count": motor_limiting_count,
        "timestamps_strictly_increasing": all(
            right.timestamp_s > left.timestamp_s
            for left, right in pairwise(samples)
        ),
        "non_finite_values_observed": not bool(
            np.all(np.isfinite(attitude_errors)) and np.all(np.isfinite(body_rates))
        ),
        "state_was_integrated": False,
        "performance_claim": None,
    }
    return InnerLoopHoldExperimentResult(
        source=source,
        seed=seed,
        dt_control_s=float(dt_control_s),
        state_was_integrated=False,
        samples=tuple(samples),
        metrics=metrics,
    )
